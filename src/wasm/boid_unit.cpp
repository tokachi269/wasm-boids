#include "boid_unit.h"

#include "boids_buffers.h"
#include "boids_simulation.h"
#include "steering_environment.h"
#include "pool_accessor.h"
#include "simulation_tuning.h"
#include "spatial_query.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cmath>
#include <cstddef>
#include <future>
#include <glm/glm.hpp>
#include <glm/gtc/random.hpp>
#include <glm/gtx/quaternion.hpp>
#include <glm/gtx/rotate_vector.hpp>
#include <glm/gtx/string_cast.hpp>
#include <iterator>
#include <limits>
#include <stack>
#include <thread>
#include <utility>
#include <vector>



namespace {

inline BoidSimulation &simulationFor(const BoidUnit *unit) {
  if (!unit || !unit->simulation) {
    std::abort();
  }
  return *unit->simulation;
}

constexpr float kLeafDensityMinRadius = 0.25f;
// simpleDensity の計算モード（0: 重心法、1: 全ペア、2: サンプルペア）
constexpr int kLeafSimpleDensityMode = 2;
constexpr float kLeafSimpleDensityEpsilon = 1e-4f;
constexpr std::size_t kCandidateCacheLimit = 16384; // thread-local reuse上限
constexpr std::size_t kPredatorCacheLimit = 8192;
constexpr float kPredatorChaseScale = 6.0f;   // τ から追跡可能時間を算出する係数
constexpr float kPredatorRestScale = 3.0f;    // τ から休憩時間を算出する係数
constexpr float kPredatorChaseMin = 3.5f;     // 追跡時間の下限（秒）
constexpr float kPredatorChaseMax = 10.0f;    // 追跡時間の上限（秒）
constexpr float kPredatorRestMin = 2.0f;      // 休憩時間の下限（秒）
constexpr float kPredatorRestMax = 7.0f;      // 休憩時間の上限（秒）
constexpr float kPredatorRestSpeedScale = 0.45f; // 休憩時に維持する速度スケール
constexpr float kPredatorTargetClusterMinWeight = 0.25f;
constexpr float kPredatorTargetClusterMaxAge = 0.75f;
constexpr float kPredatorTargetSearchAlertScale = 2.0f;
constexpr float kPredatorTargetKeepScale = 2.0f;
constexpr float kPredatorCaptureDistance = 2.0f;
constexpr float kTwoPi = 6.28318530718f;
constexpr float kReferenceSimulationStepSeconds = 5.0f / 60.0f;

inline float alphaForSimulationStep(float referenceAlpha, float dt) {
  const float alpha = glm::clamp(referenceAlpha, 0.0f, 1.0f);
  if (!(dt > 0.0f) || alpha <= 0.0f) {
    return 0.0f;
  }
  if (alpha >= 1.0f) {
    return 1.0f;
  }
  return -std::expm1(std::log1p(-alpha) *
                     (dt / kReferenceSimulationStepSeconds));
}

inline float retentionForSimulationStep(float referenceRetention, float dt) {
  const float retention = glm::clamp(referenceRetention, 0.0f, 1.0f);
  if (!(dt > 0.0f) || retention >= 1.0f) {
    return 1.0f;
  }
  if (retention <= 0.0f) {
    return 0.0f;
  }
  return std::exp(std::log(retention) *
                  (dt / kReferenceSimulationStepSeconds));
}

struct TimeStepResponse {
  float predatorRestBlend = 0.0f;
  float predatorInfluenceRetention = 1.0f;
  float stressRiseBlend = 0.0f;
  float stressDecayAmount = 0.0f;
};

// ------------------------------------------------------------
// NaN/Inf を「作らない」ための最小限ガード
// ------------------------------------------------------------
// - 0ベクトルの正規化を避け、以降の計算へ NaN が伝播するのを防ぐ。
// - isfinite のような重い判定は避け、length2 の閾値チェックだけで済ませる。
constexpr float kSafeNormalizeEps2 = 1e-12f;

inline glm::vec3 safeNormalizeOr(const glm::vec3 &v,
                                 const glm::vec3 &fallback) {
  const float len2 = glm::length2(v);
  if (!(len2 > kSafeNormalizeEps2)) {
    return fallback;
  }
  return v * (1.0f / glm::sqrt(len2));
}

inline float fastHash01(uint32_t x) {
  x ^= x >> 16;
  x *= 0x7feb352du;
  x ^= x >> 15;
  x *= 0x846ca68bu;
  x ^= x >> 16;
  return float(x & 0x00ffffffu) * (1.0f / 16777215.0f);
}

// 個体ごとに独立で、時間とともになめらかに変わるゆらぎ。平均0、標準偏差はおよそ1。
// 曲がり具合のゆらぎが魚の軌跡をよく表す (Gautrais et al. 2009, 10.1007/s00285-008-0198-7)。
inline float swimNoise(uint32_t stableId, uint32_t channel, float time) {
  const uint32_t key = stableId * 2654435761u + channel * 974711u;
  const float shifted = time + fastHash01(key);
  const float step = std::floor(shifted);
  const float t = shifted - step;
  const uint32_t index = static_cast<uint32_t>(step);
  const float from = fastHash01(key ^ (index * 747796405u));
  const float to = fastHash01(key ^ ((index + 1u) * 747796405u));
  return (glm::mix(from, to, t * t * (3.0f - 2.0f * t)) - 0.5f) * 4.0f;
}

// 尾を振って加速している間なら true。残りの時間は惰性で進む。
// 間隔は個体ごとに違い、振っている長さも毎回変わる。
inline bool isTailBeating(uint32_t stableId, float bodyLength, float time) {
  const uint32_t key = stableId * 1597334677u;
  // 大きい魚ほど間隔が長い（実時間の秒）。イワシの大きさで約1.2秒。
  const float interval = 1.7f * glm::sqrt(glm::max(bodyLength, 0.05f)) *
                         (0.75f + 0.5f * fastHash01(key));
  const float shifted = time / interval + fastHash01(key + 1u);
  const float step = std::floor(shifted);
  const uint32_t index = static_cast<uint32_t>(step);
  return shifted - step < 0.2f + 0.3f * fastHash01(key ^ (index * 747796405u));
}

// 1 - exp(-rate * dt) の軽量近似。dt が大きくても 1 を超えない。
inline float blendForRate(float rate, float dt) {
  const float amount = rate * dt;
  return amount / (1.0f + amount);
}

inline bool tryNormalizeXZ(const glm::vec3 &v, glm::vec3 &out) {
  const float xzLen2 = v.x * v.x + v.z * v.z;
  if (!(xzLen2 > kSafeNormalizeEps2)) {
    return false;
  }
  out = glm::vec3(v.x, 0.0f, v.z) * (1.0f / glm::sqrt(xzLen2));
  return true;
}

inline std::size_t densitySampleIndex(std::size_t sample, std::size_t count) {
  if (count <= 1) {
    return 0;
  }

  constexpr std::uint32_t kMul = 2654435761u;
  const std::uint32_t mixed =
      (static_cast<std::uint32_t>(sample) + 1u) * kMul;
  return static_cast<std::size_t>(mixed % static_cast<std::uint32_t>(count));
}

float computeLeafSimpleDensity(const int *indices, std::size_t count,
                               const SoABuffers &buffers,
                               const SpeciesParams &speciesParams) {
  if (!indices || count == 0) {
    return 0.0f;
  }

  const float baseRange =
      glm::max(speciesParams.separationRange * 0.5f, kLeafDensityMinRadius);
  const float smoothing = baseRange > 1e-5f ? baseRange : kLeafDensityMinRadius;
  const float smoothingSq = smoothing * smoothing + kLeafSimpleDensityEpsilon;

  if (count <= 1) {
    return 1.0f / smoothingSq;
  }

  if (kLeafSimpleDensityMode == 0) {
    glm::vec3 centroid(0.0f);
    for (std::size_t i = 0; i < count; ++i) {
      centroid += buffers.positions[indices[i]];
    }
    const float invCount = 1.0f / static_cast<float>(count);
    centroid *= invCount;

    float sumSq = 0.0f;
    for (std::size_t i = 0; i < count; ++i) {
      glm::vec3 delta = buffers.positions[indices[i]] - centroid;
      sumSq += glm::dot(delta, delta);
    }
    const float meanSq = sumSq * invCount;
    return 1.0f / (meanSq + smoothingSq);
  }

  if (kLeafSimpleDensityMode == 1) {
    const float invPairs =
        2.0f /
        (static_cast<float>(count) * static_cast<float>(count - 1));
    float accum = 0.0f;
    for (std::size_t i = 0; i + 1 < count; ++i) {
      const glm::vec3 &a = buffers.positions[indices[i]];
      for (std::size_t j = i + 1; j < count; ++j) {
        glm::vec3 diff = a - buffers.positions[indices[j]];
        float distSq = glm::dot(diff, diff);
        accum += 1.0f / (distSq + smoothingSq);
      }
    }
    return accum * invPairs;
  }

  static constexpr std::pair<std::size_t, std::size_t> kSamplePairs[] = {
      {0, 1},  {0, 3},  {0, 7},  {1, 2},  {1, 5},  {2, 3},
      {2, 6},  {3, 4},  {4, 5},  {4, 7},  {5, 6},  {6, 7},
      {0, 11}, {3, 9},  {5, 10}, {8, 11}};
  float accum = 0.0f;
  float weight = 0.0f;
  for (const auto &pair : kSamplePairs) {
    const std::size_t left = densitySampleIndex(pair.first, count);
    const std::size_t right = densitySampleIndex(pair.second, count);
    if (left == right) {
      continue;
    }

    const glm::vec3 &a = buffers.positions[indices[left]];
    const glm::vec3 &b = buffers.positions[indices[right]];
    glm::vec3 diff = a - b;
    float distSq = glm::dot(diff, diff);
    accum += 1.0f / (distSq + smoothingSq);
    weight += 1.0f;
  }
  if (weight <= 0.0f) {
    return 1.0f / smoothingSq;
  }
  return accum / weight;
}

} // namespace

bool BoidUnit::isBoidUnit() const { return children.empty(); }

/**
 * 小角度近似を使用した軽量回転関数。
 *
 * 近似条件: sinθ ≈ θ, cosθ ≈ 1
 * 軸がほぼゼロベクトルの場合は回転をスキップ
 */
inline glm::vec3 approxRotate(const glm::vec3 &v, const glm::vec3 &axis,
                              float angle) {
  // 軽量化: 小角度近似をさらに簡略化
  // sinθ ≈ θ, cosθ ≈ 1 を前提に、外積計算を最小化
  constexpr float EPSILON = 1e-6f;
  float axisLength2 = glm::length2(axis);

  // 軸がほぼゼロベクトルの場合は回転をスキップ
  if (axisLength2 < EPSILON) {
    return v;
  }

  // 軸を正規化して回転を計算
  glm::vec3 normalizedAxis = axis * (1.0f / glm::sqrt(axisLength2));
  return v + angle * glm::cross(normalizedAxis, v);
}

// 魚体の衝突判定をカプセルで近似する際の端点情報。
struct CapsuleSegment {
  glm::vec3 a;  // 尾側端点
  glm::vec3 b;  // 頭側端点
  float radius; // 体の半径
};

// 姿勢クォータニオンから前方ベクトルを取り出す。数値が崩れた場合は Z+
// にフォールバック。
inline glm::vec3 forwardFromOrientation(const glm::quat &q) {
  glm::vec3 forward = glm::rotate(q, glm::vec3(0.0f, 0.0f, 1.0f));
  float len2 = glm::length2(forward);
  if (len2 < 1e-10f) {
    return glm::vec3(0.0f, 0.0f, 1.0f);
  }
  return forward * (1.0f / glm::sqrt(len2));
}

// 位置・姿勢・魚種パラメータからカプセルを生成する。
inline CapsuleSegment makeCapsule(const glm::vec3 &pos, const glm::quat &ori,
                                  const SpeciesParams &params) {
  glm::vec3 forward = forwardFromOrientation(ori);
  float headOffset = params.bodyHeadLength;
  float tailOffset = params.bodyTailLength;
  // headOffset
  // は前方正負どちらの指定も許容し、魚種ごとの原点位置ズレを吸収する。
  glm::vec3 head = pos + forward * headOffset;
  glm::vec3 tail = pos - forward * tailOffset;
  float radius = std::max(params.bodyRadius, 0.0f);
  return {tail, head, radius};
}

// 2線分間の最接近点を求め、平方距離を返すワーク関数。
inline float closestPointsOnSegments(const glm::vec3 &p1, const glm::vec3 &q1,
                                     const glm::vec3 &p2, const glm::vec3 &q2,
                                     glm::vec3 &c1, glm::vec3 &c2) {
  constexpr float EPS = 1e-6f;
  glm::vec3 d1 = q1 - p1;
  glm::vec3 d2 = q2 - p2;
  glm::vec3 r = p1 - p2;
  float a = glm::dot(d1, d1);
  float e = glm::dot(d2, d2);
  float f = glm::dot(d2, r);
  float s, t;

  if (a <= EPS && e <= EPS) {
    c1 = p1;
    c2 = p2;
    return glm::length2(c1 - c2);
  }

  if (a <= EPS) {
    s = 0.0f;
    t = glm::clamp(f / e, 0.0f, 1.0f);
  } else {
    float c = glm::dot(d1, r);
    if (e <= EPS) {
      t = 0.0f;
      s = glm::clamp(-c / a, 0.0f, 1.0f);
    } else {
      float b = glm::dot(d1, d2);
      float denom = a * e - b * b;
      if (denom > EPS) {
        s = glm::clamp((b * f - c * e) / denom, 0.0f, 1.0f);
      } else {
        s = 0.0f;
      }
      t = (b * s + f) / e;
      if (t < 0.0f) {
        t = 0.0f;
        s = glm::clamp(-c / a, 0.0f, 1.0f);
      } else if (t > 1.0f) {
        t = 1.0f;
        s = glm::clamp((b - c) / a, 0.0f, 1.0f);
      }
    }
  }

  c1 = p1 + d1 * s;
  c2 = p2 + d2 * t;
  return glm::length2(c1 - c2);
}

// cross(oldDir, newDir) が退化（ほぼ平行/反平行）した場合でも、
// 旋回制限が必ず働くようにフォールバック軸を生成する。
// - oldDir は単位ベクトル想定。
// - 戻り値も単位ベクトル。
static inline glm::vec3 buildFallbackTurnAxis(const glm::vec3 &oldDir) {
  // oldDir と直交しやすい基準軸を選ぶ
  const glm::vec3 up(0.0f, 1.0f, 0.0f);
  const glm::vec3 right(1.0f, 0.0f, 0.0f);

  glm::vec3 axis = glm::cross(oldDir, up);
  float axisLen2 = glm::length2(axis);
  if (axisLen2 < 1e-8f) {
    axis = glm::cross(oldDir, right);
    axisLen2 = glm::length2(axis);
  }
  if (axisLen2 < 1e-12f) {
    // oldDir が NaN などで壊れている異常ケース。とにかく固定軸で返す。
    return glm::vec3(0.0f, 1.0f, 0.0f);
  }
  return axis * (1.0f / glm::sqrt(axisLen2));
}

// 魚から見える仲間の濃さ。同じ種を粗い格子にまとめ、個体数と重心だけを持つ。
struct SchoolMassCell {
  int speciesId;
  float weight;
  glm::vec3 center;
};
// 葉ごとに走査するので、ある種から見た仲間と避ける相手をあらかじめ分けておく。
struct VisibleSchoolMass {
  // どれも x 順。見える範囲だけを走査する
  std::vector<SchoolMassCell> own;
  std::vector<SchoolMassCell> ownFar; // 遠くまで見渡すための粗い格子
  float ownWeight = 0.0f; // 同じ種の合計の匹数
  std::vector<SchoolMassCell> avoided;
};
static std::vector<VisibleSchoolMass> visibleSchoolMass; // 添字は種

// 同じ種で同じ格子にあるものを、重心と個体数にまとめて x 順に並べる。
static void mergeByCell(const std::vector<SchoolMassCell> &parts,
                        float cellSize, std::vector<SchoolMassCell> &cells) {
  static std::unordered_map<uint64_t, std::size_t> cellIndices;
  cells.clear();
  cellIndices.clear();
  for (const SchoolMassCell &part : parts) {
    const glm::ivec3 cell = glm::ivec3(glm::floor(part.center / cellSize));
    const auto pack = [](int value) {
      return static_cast<uint64_t>(value) & 0xffffu;
    };
    const uint64_t key = (static_cast<uint64_t>(part.speciesId) << 48) |
                         (pack(cell.x) << 32) | (pack(cell.y) << 16) |
                         pack(cell.z);
    const auto [it, inserted] = cellIndices.try_emplace(key, cells.size());
    if (inserted) {
      cells.push_back({part.speciesId, 0.0f, glm::vec3(0.0f)});
    }
    SchoolMassCell &mass = cells[it->second];
    mass.weight += part.weight;
    mass.center += (part.center - mass.center) * (part.weight / mass.weight);
  }
  std::sort(cells.begin(), cells.end(),
            [](const SchoolMassCell &a, const SchoolMassCell &b) {
              return a.center.x < b.center.x;
            });
}

static void
collectSchoolMass(const std::vector<SpatialGroup> &groups,
                  const std::vector<SpeciesParams> &speciesParams) {
  static std::vector<SchoolMassCell> parts, cells, largeCells, farCells;
  parts.clear();
  float total = 0.0f;
  for (const SpatialGroup &group : groups) {
    parts.push_back(
        {group.speciesId, static_cast<float>(group.count), group.center});
    total += static_cast<float>(group.count);
  }
  mergeByCell(parts, 1.0f, cells);
  mergeByCell(cells, 2.0f, largeCells);
  mergeByCell(largeCells, 4.0f, farCells);
  // 個体数が多いと群れも大きいので、粗い格子で見ても形は変わらない。走査を減らす。
  constexpr float kLargeSchool = 30000.0f;
  const std::vector<SchoolMassCell> &ownCells =
      total > kLargeSchool ? largeCells : cells;

  visibleSchoolMass.resize(speciesParams.size());
  for (std::size_t sid = 0; sid < visibleSchoolMass.size(); ++sid) {
    VisibleSchoolMass &visible = visibleSchoolMass[sid];
    const auto isOwn = [&](const SchoolMassCell &mass) {
      return mass.speciesId == static_cast<int>(sid);
    };
    visible.own.clear();
    std::copy_if(ownCells.begin(), ownCells.end(),
                 std::back_inserter(visible.own), isOwn);
    visible.ownFar.clear();
    std::copy_if(farCells.begin(), farCells.end(),
                 std::back_inserter(visible.ownFar), isOwn);
    visible.ownWeight = 0.0f;
    for (const SchoolMassCell &mass : visible.ownFar) {
      visible.ownWeight += mass.weight;
    }
    visible.avoided.clear();
    if (speciesParams[sid].isPredator) continue; // 捕食者との関係は脅威と追跡で扱う
    for (const SchoolMassCell &mass : cells) {
      if (!isOwn(mass) && !speciesParams[mass.speciesId].isPredator) {
        visible.avoided.push_back(mass);
      }
    }
  }
}

// 捕食者を恐れない大きさの種は襲われない。
static bool isHuntable(const SpeciesParams &params) {
  return !params.isPredator && params.predatorAlertRadius > 0.0f;
}

// ある場所の魚から見た周囲の仲間。
struct Companions {
  glm::vec3 toward;    // 見えている仲間のいる向き (長さ 0〜1、囲まれていれば0)
  float isolation;     // 遠くに見える群れへ戻りたい度合い (1=はぐれて、仲間がほとんどいない)
  glm::vec3 center;    // 見えている仲間の重心
  float longing;       // もっと仲間のいる所へ寄りたい度合い (0=十分な数がいる)
  float oneSided;      // 仲間が片側に偏って見える度合い (0=囲まれている、1=群れの端)
  glm::vec3 avoidance; // 別の種のまとまりから離れる向き (長さ 0〜1)
};

// x が中心から range 以内にあるまとまりだけを渡す。
template <typename Visit>
static void visitNear(const std::vector<SchoolMassCell> &cells, float centerX,
                      float range, const Visit &visit) {
  auto cell = std::lower_bound(
      cells.begin(), cells.end(), centerX - range,
      [](const SchoolMassCell &mass, float x) { return mass.center.x < x; });
  for (; cell != cells.end() && cell->center.x < centerX + range; ++cell) {
    visit(*cell);
  }
}

// 後ろへ引く力は、速さを保って泳ぐ魚の向きを変えられない。
// 目標が後ろにあるときは、同じ強さで横へ回り込む力に変える。
static glm::vec3 turnToward(const glm::vec3 &pull, const glm::vec3 &heading) {
  const float ahead = glm::dot(pull, heading);
  if (ahead >= 0.0f) return pull;
  const glm::vec3 sideways = pull - heading * ahead;
  const float length2 = glm::length2(sideways);
  if (length2 < 1e-12f) return pull;
  return sideways * glm::sqrt(glm::length2(pull) / length2);
}

static Companions lookAround(const SpatialGroup &group, float nearRange,
                             float sightRange, float schoolSize,
                             float anxiety) {
  constexpr float kOtherSpeciesRange = 2.5f;
  const float enough = glm::max(schoolSize, 1.0f);
  const float fewCompanions = glm::min(30.0f, 0.5f * enough);
  const VisibleSchoolMass &visible = visibleSchoolMass[group.speciesId];
  glm::vec3 avoidance(0.0f);
  visitNear(visible.avoided, group.center.x, kOtherSpeciesRange,
            [&](const SchoolMassCell &mass) {
    const float distanceSq = glm::distance2(mass.center, group.center);
    if (distanceSq >= kOtherSpeciesRange * kOtherSpeciesRange ||
        distanceSq < 1e-6f) {
      return;
    }
    // 少ない側ほど大きく譲る。
    const float distance = glm::sqrt(distanceSq);
    const float yielding =
        mass.weight / (mass.weight + static_cast<float>(group.count));
    avoidance += (group.center - mass.center) / distance *
                 (yielding * (1.0f - distance / kOtherSpeciesRange));
  });
  const float avoidanceLength = glm::length(avoidance);
  if (avoidanceLength > 1.0f) avoidance /= avoidanceLength;

  glm::vec3 direction(0.0f);
  glm::vec3 offsets(0.0f);
  float weightSum = 0.0f;
  float seenWeight = 0.0f;
  const auto lookWithin = [&](const std::vector<SchoolMassCell> &cells, float range) {
    direction = offsets = glm::vec3(0.0f);
    weightSum = seenWeight = 0.0f;
    visitNear(cells, group.center.x, range, [&](const SchoolMassCell &mass) {
      const glm::vec3 offset = mass.center - group.center;
      const float distanceSq = glm::length2(offset);
      if (distanceSq >= range * range) return;
      const float distance = glm::sqrt(distanceSq);
      // 範囲の端で急に見え隠れしないようにする。
      const float weight =
          mass.weight * (1.0f - glm::smoothstep(0.8f * range, range, distance));
      seenWeight += mass.weight;
      weightSum += weight;
      offsets += offset * weight;
      // 自分のいる格子は向きを持たない。
      direction += offset * (weight / glm::max(distance, 0.5f));
    });
  };
  lookWithin(visible.own, nearRange);
  const float longing =
      1.0f - glm::smoothstep(0.5f * enough, enough, seenWeight);
  const float oneSided =
      weightSum > 1e-6f ? glm::length(direction) / weightSum : 1.0f;
  // はぐれて仲間がほとんど見えない魚は、遠くまで探す。まとまって離れた魚も、
  // 遠くに見える群れに比べて自分たちがごく少数なら、大きい群れの方を選ぶ。
  constexpr float kTinyShare = 0.005f;  // これ以下なら、はぐれたのと同じ
  constexpr float kStableShare = 0.025f; // これ以上なら、別の群れとして泳ぐ
  const float nearWeight = seenWeight;
  float isolation = nearWeight < fewCompanions ? 1.0f : 0.0f;
  if (sightRange > nearRange &&
      (isolation > 0.0f ||
       nearWeight < kStableShare * glm::min(visible.ownWeight, enough))) {
    lookWithin(visible.ownFar, sightRange);
    isolation = glm::max(
        isolation, 1.0f - glm::smoothstep(kTinyShare, kStableShare,
                                          nearWeight / glm::min(seenWeight, enough)));
  }
  if (isolation <= 0.0f && anxiety > 0.05f) {
    // 怖い思いをした魚は、一緒に逃げた数匹では安心せず、周りの大きな群れを探す。
    lookWithin(visible.own, glm::min(2.5f * nearRange, sightRange));
  }
  if (weightSum <= 1e-6f) {
    return {glm::vec3(0.0f), isolation, group.center, longing, oneSided, avoidance};
  }
  direction /= weightSum;
  return {direction, isolation, group.center + offsets / weightSum, longing,
          oneSided, avoidance};
}

static void updateBoidKinematics(BoidUnit *unit, int gIdx, float dt,
                                 const TimeStepResponse &response) {
  BoidSimulation &simulation = simulationFor(unit);
  const auto &globalSpeciesParams = simulation.getSpeciesParamsList();
  const float framePhaseBase =
      simulation.getSimulationTimeSeconds() * 60.0f;
    const int sid = unit->buf->speciesIds[gIdx];
    glm::vec3 velocity = unit->buf->velocities[gIdx];
    glm::vec3 acceleration = unit->buf->accelerations[gIdx];
    glm::vec3 position = unit->buf->positions[gIdx];
    const bool isPredator = globalSpeciesParams[sid].isPredator;
    const float predatorRestTimer =
      isPredator ? unit->buf->predatorRestTimers[gIdx] : 0.0f;
    const float predatorChaseTimer =
      isPredator ? unit->buf->predatorChaseTimers[gIdx] : 0.0f;
    const bool predatorOnBreak = isPredator && predatorRestTimer > 0.0f;
    const float predatorWarmup =
      isPredator ? glm::clamp(predatorChaseTimer * 0.3f, 0.2f, 1.0f) : 1.0f;

    // Guide/Obstacleは現在状態から追加steeringを返すだけで、
    // 近傍相互作用やkinematicsの更新順は変えない。
    const int stableId = unit->buf->ids[gIdx];
    if (stableId >= 0) {
      SteeringEnvironment &steering = simulation.getSteeringEnvironment();
      const bool retainsAvoidanceSide = steering.usesAvoidanceMemory();
      ObstacleAvoidanceMemory avoidanceMemory;
      if (retainsAvoidanceSide) {
        avoidanceMemory.obstacleId = unit->buf->obstacleAvoidanceIds[gIdx];
        avoidanceMemory.tangent =
            unit->buf->obstacleAvoidanceTangents[gIdx];
      }
      acceleration += steering.computeSteering(
          position, velocity, static_cast<uint32_t>(stableId),
          avoidanceMemory);
      if (retainsAvoidanceSide) {
        unit->buf->obstacleAvoidanceIds[gIdx] = avoidanceMemory.obstacleId;
        unit->buf->obstacleAvoidanceTangents[gIdx] = avoidanceMemory.tangent;
      }
    }

    // UI から渡される「逃避優先度」。
    // 低値域はデッドゾーンで0扱いにする。
    // - 逃避優先度は“逃避処理のON/OFF兼スケール”として扱い、別ルートで逃げないようにする。
    // - isPredator の個体には適用しない（捕食者側の追跡/休憩は別の目的）。
    const float rawEscapeWeight =
      glm::clamp(gSimulationTuning.maxEscapeWeight, 0.0f, 1.0f);
    constexpr float kEscapeWeightDeadzone = 0.02f;
    const float effectiveEscapeWeight =
      (rawEscapeWeight <= kEscapeWeightDeadzone)
        ? 0.0f
        : (rawEscapeWeight - kEscapeWeightDeadzone) / (1.0f - kEscapeWeightDeadzone);
    const bool escapeFeatureEnabled = !isPredator && (effectiveEscapeWeight > 0.0f);

    // -----------------------------------------------
    // 捕食者専用の追跡加速度を加算
    // -----------------------------------------------
    if (globalSpeciesParams[sid].isPredator && !predatorOnBreak &&
      unit->buf->predatorTargetIndices[gIdx] >= 0) {
      const int tgtIdx = unit->buf->predatorTargetIndices[gIdx];
      // ターゲットが不正な場合は追跡加速を適用しない。
      // （この後のターゲット再選択ロジックで置き換わる想定）
      if (tgtIdx < 0 || tgtIdx >= static_cast<int>(unit->buf->positions.size())) {
        // no-op
      } else if (unit->buf->speciesIds[tgtIdx] < 0 ||
                 unit->buf->speciesIds[tgtIdx] >=
                     static_cast<int>(globalSpeciesParams.size()) ||
                 globalSpeciesParams[unit->buf->speciesIds[tgtIdx]].isPredator) {
        // no-op
      } else {
        const glm::vec3 tgtPos = unit->buf->positions[tgtIdx];
      glm::vec3 diff = tgtPos - position;
      float d2 = glm::dot(diff, diff);
      if (d2 > 1e-4f) {
        float dist = glm::sqrt(d2);
        glm::vec3 chaseDir = diff / dist;
        float desiredSpeed = globalSpeciesParams[sid].maxSpeed;

        glm::vec3 desiredVel = chaseDir * desiredSpeed;
        glm::vec3 chaseAcc = (desiredVel - velocity) * predatorWarmup;
        acceleration += chaseAcc;
      }
      }
    } else if (predatorOnBreak) {
      // 休憩（離脱）中: 直近の獲物中心から「離れる」方向へ進ませる。
      // 方向が未設定の場合のみ、従来の wander にフォールバック。
      glm::vec3 disengage = unit->buf->predatorDisengageDirs[gIdx];
      const float d2 = glm::length2(disengage);
      glm::vec3 restDir;
      if (d2 > 1e-6f) {
        restDir = disengage * (1.0f / glm::sqrt(d2));
      } else {
        const float wanderSeed =
            fastHash01(uint32_t(unit->buf->ids[gIdx]) * 747796405u);
        const float wanderPhase = wanderSeed * kTwoPi + framePhaseBase * 0.05f;
        restDir = glm::vec3(std::cos(wanderPhase), 0.0f, std::sin(wanderPhase));
      }
      const float restSpeed =
          globalSpeciesParams[sid].maxSpeed * kPredatorRestSpeedScale * 0.6f;
      const glm::vec3 desiredVel = restDir * restSpeed;
      acceleration = glm::mix(
          acceleration, desiredVel - velocity, response.predatorRestBlend);
    } else if (globalSpeciesParams[sid].isPredator &&
               unit->buf->predatorTargetIndices[gIdx] < 0) {
      // ターゲット未確定: 群れ（獲物密集）へ突っ込むフェーズ
      const glm::vec3 approach = unit->buf->predatorApproachDirs[gIdx];
      const float a2 = glm::length2(approach);
      if (a2 > 1e-6f) {
        const glm::vec3 approachDir = approach * (1.0f / glm::sqrt(a2));
        const float desiredSpeed = globalSpeciesParams[sid].maxSpeed * 0.85f;
        const glm::vec3 desiredVel = approachDir * desiredSpeed;
        acceleration += (desiredVel - velocity) * predatorWarmup * 0.75f;
      }
    }

    const SimulationTuningParams &tuning = gSimulationTuning;
    const SpeciesParams &params = globalSpeciesParams[sid];
    const float individual = fastHash01(uint32_t(stableId) * 2654435761u);

    // 直接見た脅威と、近傍から伝わった脅威の強い方を使う。
    float threat = 0.0f;
    if (escapeFeatureEnabled) {
      threat = glm::clamp(glm::max(unit->buf->predatorThreats[gIdx],
                                   unit->buf->relayedThreats[gIdx]),
                          0.0f, 1.0f);
      const glm::vec3 influence = unit->buf->predatorInfluences[gIdx];
      const float influenceLength2 = glm::length2(influence);
      if (threat > 0.02f && influenceLength2 > 1e-6f) {
        const glm::vec3 fleeDir = influence / glm::sqrt(influenceLength2);
        const float escapeBlend =
            BoidUnit::easeOut(threat) * effectiveEscapeWeight;
        acceleration = glm::mix(
            acceleration, fleeDir * (tuning.baseEscapeStrength * (1.0f + threat)),
            escapeBlend);
      }
    }
    unit->buf->predatorThreats[gIdx] =
        glm::max(threat - tuning.threatDecay * dt, 0.0f);
    unit->buf->relayedThreats[gIdx] = 0.0f;

    // -----------------------------------------------
    // 共通処理: steering は向きだけを決め、速さとは独立に旋回する
    // -----------------------------------------------
    constexpr float MIN_DIR_LEN2 = 1e-8f;
    const float oldSpeed2 = glm::length2(velocity);
    const float oldSpeed = glm::sqrt(oldSpeed2);
    const glm::vec3 oldDir = oldSpeed2 > MIN_DIR_LEN2
                                 ? velocity / oldSpeed
                                 : glm::vec3(0.0f, 0.0f, 1.0f);
    const glm::vec3 desiredDir = safeNormalizeOr(oldDir + acceleration, oldDir);

    // 目標速度。平常時は個体差と仲間との位置関係で変わり、脅威で一気に上がる。
    float targetSpeed = params.maxSpeed;
    float speedLimit = params.maxSpeed;
    float speedRate = params.lambda;
    bool coasting = false;
    float hurry = 0.0f; // 逃げたあと、仲間のもとへ急ぐ度合い
    if (isPredator) {
      if (predatorOnBreak) {
        targetSpeed *= kPredatorRestSpeedScale;
      } else if (unit->buf->predatorTargetIndices[gIdx] < 0) {
        targetSpeed *= 0.85f;
      }
    } else {
      // 先にいる仲間を追うときは速め、近づきすぎたら緩める。
      const float along =
          glm::clamp(glm::dot(acceleration, oldDir) * 0.6f, -0.6f, 0.6f);
      const float calmSpeed = params.maxSpeed * (0.75f + 0.3f * individual) *
                              (1.0f + along);
      // 尾を振って加速し、そのあと水の抵抗で遅くなりながら惰性で進む。
      float strokeSpeed = calmSpeed;
      // 怖い思いをしたあとは惰性で休まず、仲間を追うときは逃げるときに近い速さを出す。
      const float anxiety = unit->buf->stresses[gIdx];
      hurry = anxiety * glm::clamp(along / 0.3f, 0.0f, 1.0f);
      const float glide = params.glide * (1.0f - glm::max(threat, anxiety));
      if (glide > 0.0f) {
        coasting = !isTailBeating(static_cast<uint32_t>(stableId),
                                  params.bodyTailLength - params.bodyHeadLength,
                                  simulation.getSimulationTimeSeconds());
        strokeSpeed *= coasting ? 1.0f - glide : 1.0f + glide;
        // 仲間に近づきすぎたときは、惰性に任せずひれで止まる。
        if (coasting && oldSpeed > strokeSpeed &&
            oldSpeed < calmSpeed * (1.0f + glide) * 1.05f) {
          constexpr float kWaterDrag = 0.1f; // 惰性で遅くなる速さ (1/sim sec)
          speedRate = kWaterDrag * oldSpeed / glm::max(oldSpeed - strokeSpeed, 1e-4f);
        }
      }
      speedLimit = params.maxSpeed * glm::max(tuning.escapeSpeedScale, 1.0f);
      const float urgency = glm::max(threat, 0.8f * hurry);
      targetSpeed = glm::mix(strokeSpeed, speedLimit, urgency);
      if (targetSpeed > oldSpeed) {
        speedRate = glm::mix(params.lambda, 5.0f, urgency);
      }
    }
    const float speed =
        oldSpeed + (targetSpeed - oldSpeed) * blendForRate(speedRate, dt);
    if (simulation.isBehaviorInspectorTarget(gIdx)) {
      simulation.recordBehaviorDesiredMotion(gIdx, desiredDir, targetSpeed);
    }

    // 角速度を状態として持ち、目標の角速度へ torqueStrength の速さで近づける。
    // maxTurnAngle は角速度の上限。驚いた瞬間だけ C-start のように鋭く曲がる。
    glm::vec3 &spin = unit->buf->angularVelocities[gIdx];
    glm::vec3 targetSpin(0.0f);
    const float spinLimit = params.maxTurnAngle * (1.0f + 4.0f * threat);
    glm::vec3 turnAxis = glm::cross(oldDir, desiredDir);
    const float turnAxisLength = glm::length(turnAxis);
    // 大きな角度は spinLimit で頭打ちになるので、小さな角度だけ正確なら足りる。
    const float angle =
        glm::dot(oldDir, desiredDir) > 0.0f
            ? turnAxisLength * (1.0f + turnAxisLength * turnAxisLength / 6.0f)
            : 0.5f * glm::pi<float>();
    if (angle > 1e-5f) {
      turnAxis = turnAxisLength > 1e-4f ? turnAxis / turnAxisLength
                                : buildFallbackTurnAxis(oldDir);
      constexpr float kTurnResponse = 3.0f; // 目標方向へ寄せる速さ (1/sec)
      const float wanted = angle * kTurnResponse * (1.0f + 3.0f * threat);
      if (wanted > spinLimit && simulation.isBehaviorInspectorTarget(gIdx)) {
        simulation.recordBehaviorTurnLimited(gIdx);
      }
      targetSpin = turnAxis * glm::min(wanted, spinLimit);
    }
    // 仲間の影響とは別に、魚は自分でも向きを変え続ける。脅威のもとでは逃避を優先する。
    if (params.wander > 0.0f) {
      constexpr float kWanderSeconds = 1.5f; // 同じ向きに曲がり続ける長さ（実時間）
      const float time = simulation.getSimulationTimeSeconds() / kWanderSeconds;
      const uint32_t id = static_cast<uint32_t>(stableId);
      const glm::vec3 side =
          safeNormalizeOr(glm::vec3(oldDir.z, 0.0f, -oldDir.x), glm::vec3(0.0f));
      targetSpin += (glm::vec3(0.0f, swimNoise(id, 0u, time), 0.0f) +
                     side * (0.3f * swimNoise(id, 1u, time))) *
                    (params.wander * (1.0f - threat) *
                     // 向きを変えるのは、主に尾を振っている間。
                     (params.glide > 0.0f ? (coasting ? 0.4f : 2.2f) : 1.0f));
    }
    const float torque = params.torqueStrength * (1.0f + 3.0f * threat);
    spin += (targetSpin - spin) * blendForRate(torque, dt);
    spin -= oldDir * glm::dot(spin, oldDir); // 体軸まわりの回転は向きを変えない
    float turnSpeed = glm::length(spin);
    if (turnSpeed > spinLimit) {
      spin *= spinLimit / turnSpeed;
      turnSpeed = spinLimit;
    }
    glm::vec3 newDir = oldDir;
    if (turnSpeed > 1e-6f) {
      newDir = safeNormalizeOr(
          approxRotate(oldDir, spin / turnSpeed, turnSpeed * dt), oldDir);
    }

    // -----------------------------------------------
    // 共通処理: 水平トルク（tilt補正）
    // -----------------------------------------------
    float tilt = newDir.y;
    if (fabsf(tilt) > 1e-4f) {
      // newDir がほぼ真上/真下を向くと (x,z) がゼロになり normalize が NaN になり得る。
      // その場合は水平化トルクをスキップして姿勢を壊さない。
      glm::vec3 flatDir;
      if (tryNormalizeXZ(newDir, flatDir)) {
        glm::vec3 axis = glm::cross(newDir, flatDir);
        const float axisLength2 = glm::length2(axis);
        if (axisLength2 > 1e-8f) {
          // 1stepに戻す角度はごく小さいので、正弦をそのまま角度とみなす。
          const float flatAngle = glm::sqrt(axisLength2);
          if (flatAngle > 1e-4f) {
            axis *= (1.0f / flatAngle);
            const float rotLimit = globalSpeciesParams[sid].horizontalTorque * dt;
            const float rot = glm::min(flatAngle, rotLimit);
            newDir = approxRotate(newDir, axis, rot);
          }
        }
      }
    }

    // -----------------------------------------------
    // 共通処理: 速度クランプと位置更新
    // -----------------------------------------------
    float finalSpeed =
        glm::clamp(speed, params.minSpeed, speedLimit);

    if (simulation.isBehaviorInspectorTarget(gIdx)) {
      simulation.recordBehaviorFinalMotion(
          gIdx, newDir, finalSpeed, finalSpeed != speed);
    }

    const glm::vec3 newVelocity = newDir * finalSpeed;
    unit->buf->velocitiesWrite[gIdx] = newVelocity;
    unit->buf->positionsWrite[gIdx] = position + newVelocity * dt;
    simulation.getSteeringEnvironment().resolvePenetration(
        unit->buf->positionsWrite[gIdx], unit->buf->velocitiesWrite[gIdx]);
    unit->buf->predatorInfluences[gIdx] *=
        response.predatorInfluenceRetention;
    glm::vec3 orientationForward =
        safeNormalizeOr(newDir, glm::vec3(0.0f, 0.0f, 1.0f));
    // 背中の向きは前の姿勢を引き継ぎ、少しずつ上へ起こす。真上や真下を向く魚では
    // 起こす力が自然に消えるので、体が急に回らない。
    constexpr float kRightingRate = 0.8f; // 背中を上へ戻す速さ (1/sim sec)
    glm::vec3 orientationUp =
        unit->buf->orientations[gIdx] * glm::vec3(0.0f, 1.0f, 0.0f) +
        glm::vec3(0.0f, kRightingRate * dt, 0.0f);
    glm::vec3 orientationRight =
        safeNormalizeOr(glm::cross(orientationUp, orientationForward),
                        glm::vec3(1.0f, 0.0f, 0.0f));
    orientationUp = glm::cross(orientationForward, orientationRight);
    unit->buf->orientationsWrite[gIdx] = glm::quat_cast(
        glm::mat3(orientationRight, orientationUp, orientationForward));
    if (unit->buf->stresses[gIdx] > 0.0f) {
      unit->buf->stresses[gIdx] -= response.stressDecayAmount;
      if (unit->buf->stresses[gIdx] < 0.0f) {
        unit->buf->stresses[gIdx] = 0.0f;
      }
    }
}

/**
 * ユニット内の Boid または子ノードを基にバウンディングスフィアを計算する。
 *
 * 処理内容:
 * - **最下位層の場合**:
 *   - Boid の位置を基に中心と半径を計算。
 * - **中間ノードの場合**:
 *   - 子ノードの中心と半径を基に親ノードの中心と半径を計算。
 *
 * 使用例:
 * - 階層構造内でユニットの境界を計算する際に使用。
 */
void BoidUnit::computeBoundingSphere() {
  BoidSimulation &simulation = simulationFor(this);
  const auto &globalSpeciesParams = simulation.getSpeciesParamsList();
  if (isBoidUnit()) {
    if (indices.empty())
    {
      simpleDensity = 0.0f;
      if (simulation.isUnitSimpleDensityRequested()) {
        simulation.setUnitSimpleDensity(id, 0.0f);
      }
      return;
    }

    // 中心を計算
    center = glm::vec3(0.0f);
    for (int gIdx : indices)
      center += buf->positions[gIdx];
    center /= static_cast<float>(indices.size());

    // 半径は「中心からの最大距離」で決める。
    // - leaf は毎フレーム更新されるため、sqrt 回数を最小化したい。
    // - 最大距離ベースなら leaf 内の全個体を確実に包含でき、探索の取りこぼしを避けやすい。
    float maxDistSq = 0.0f;
    for (int gIdx : indices) {
      const float d2 = glm::distance2(center, buf->positions[gIdx]);
      maxDistSq = std::max(maxDistSq, d2);
    }
    radius = (maxDistSq > 0.0f) ? glm::sqrt(maxDistSq) : 0.0f;

    if (simulation.isUnitSimpleDensityRequested()) {
      const SpeciesParams *densityParams = nullptr;
      SpeciesParams fallbackParams{};
      if (speciesId >= 0 &&
          speciesId < static_cast<int>(globalSpeciesParams.size())) {
        densityParams = &globalSpeciesParams[speciesId];
      } else {
        fallbackParams.separationRange =
            glm::max(radius, kLeafDensityMinRadius);
        densityParams = &fallbackParams;
      }

      if (buf && densityParams) {
        simpleDensity = computeLeafSimpleDensity(
            indices.data(), indices.size(), *buf, *densityParams);
      } else {
        simpleDensity = 0.0f;
      }
      simulation.setUnitSimpleDensity(id, simpleDensity);
    }
  } else {
    if (children.empty())
      return; // 子ノードの中心を計算 - パフォーマンス最適化
    center = glm::vec3(0.0f);
    const size_t childrenSize = children.size();
    const BoidUnit *const *childrenData = children.data();

    for (size_t i = 0; i < childrenSize; ++i) {
      center += childrenData[i]->center;
    }
    center /= static_cast<float>(childrenSize);

    // 親の球がすべての子の球を必ず包含するよう、最も遠い子の外周を使う。
    // 平均 + 標準偏差では、子が3個以上の場合に外れた子を包含できず、
    // SpatialIndex の枝刈りで本来の候補を取りこぼす可能性がある。
    float maxOuterDistance = 0.0f;
    for (size_t i = 0; i < childrenSize; ++i) {
      const BoidUnit *child = childrenData[i];
      const float baseD2 = glm::distance2(center, child->center);
      const float baseD = (baseD2 > 0.0f) ? glm::sqrt(baseD2) : 0.0f;
      maxOuterDistance = std::max(maxOuterDistance, baseD + child->radius);
    }
    radius = maxOuterDistance;
    simpleDensity = 0.0f;
    if (simulation.isUnitSimpleDensityRequested()) {
      simulation.setUnitSimpleDensity(id, 0.0f);
    }
  }
}

/** * 他のユニットとの相互作用を計算し、加速度に影響を加える。
 *
 * @param other 他の BoidUnit へのポインタ
 *
 * 処理内容:
 * - **捕食者の場合**: 木構造を使って再帰的に獲物を探索し、捕食圧を適用
 * - **通常の場合**: ユニット間でBoidの相互作用を計算
 *
 * 機能:
 * - 捕食者の逃避反応とストレス計算
 * - ユニット間のBoid相互作用による分離・凝集・整列
 */
void BoidUnit::applyInterUnitInfluence(BoidUnit *other, float dt) {
  BoidSimulation &simulation = simulationFor(this);
  const auto &globalSpeciesParams = simulation.getSpeciesParamsList();
  if (!other) {
    return;
  }
  auto applyPredatorSweep = [&](BoidUnit *predatorUnit) -> bool {
    if (!predatorUnit || !predatorUnit->isBoidUnit())
      return false;

    int predatorSid = predatorUnit->speciesId;
    if (!globalSpeciesParams[predatorSid].isPredator)
      return false;

    if (predatorUnit->indices.empty())
      return false;

    // 全非捕食者種の警戒距離の最大値（BoidSimulation 側でキャッシュ済み）
    const float predatorEffectRange = simulation.getMaxPredatorAlertRadius();
    auto *soa = predatorUnit->buf;

    // 捕食者の影響は「捕食者個体位置」を基準に球クエリする。
    // - ユニットの center/radius に依存すると列挙漏れが起きるため。
    // - 捕食者数は少ない想定なので、個体ごとのクエリを許容する。
    for (int predatorIdx : predatorUnit->indices) {
      const glm::vec3 predatorPos = soa->positions[predatorIdx];
      const glm::vec3 path =
          soa->velocities[predatorIdx] * kPredatorPathHorizon;
      const float pathLength2 = glm::length2(path);
      const glm::vec3 queryCenter = predatorPos + path * 0.5f;
      const float queryRadius =
          predatorEffectRange + 0.5f * glm::sqrt(pathLength2);

      // 捕食者スイープは「正確さ」より「それっぽさ」を優先できるため、
      // 周辺列挙を上限つき + ランダムサンプルにして空間探索コストを抑える。
      constexpr std::size_t kPredatorGuaranteedNearest = 8;
        const std::size_t oversampleLimit = kPredatorCacheLimit;

      struct PredatorSweepCandidate {
        int index;
        float distanceSq;
      };
      static thread_local std::vector<PredatorSweepCandidate> preyCandidates;
      preyCandidates.clear();
      if (preyCandidates.capacity() < oversampleLimit) {
        preyCandidates.reserve(oversampleLimit);
      }

        spatial_query::forEachBoidInSphereLimited(
          simulation, queryCenter, queryRadius, oversampleLimit,
          [&](int idxB, int groupId) {
            if (groupId == predatorUnit->id) {
              return;
            }
            const int sidB = soa->speciesIds[idxB];
            if (sidB < 0 || sidB >= static_cast<int>(globalSpeciesParams.size())) {
              return;
            }
            if (globalSpeciesParams[sidB].isPredator) {
              return;
            }
            const glm::vec3 preyPos = soa->positions[idxB];
            const glm::vec3 toTarget = preyPos - predatorPos;
            const float distSq = glm::dot(toTarget, toTarget);
            preyCandidates.push_back({idxB, distSq});
          });

        const std::size_t candidateCount = preyCandidates.size();
        const std::size_t sampleCount = candidateCount;

      const std::size_t guaranteeCount =
          std::min<std::size_t>(kPredatorGuaranteedNearest, sampleCount);
      if (guaranteeCount > 0 && candidateCount > guaranteeCount) {
        // 最近傍は必ずサンプルに含めて、捕食者直近を空けやすくする。
        std::nth_element(preyCandidates.begin(),
                         preyCandidates.begin() + guaranteeCount,
                         preyCandidates.end(),
                         [](const PredatorSweepCandidate &a,
                            const PredatorSweepCandidate &b) {
                           return a.distanceSq < b.distanceSq;
                         });
      }

      for (std::size_t i = 0; i < sampleCount; ++i) {
        const int idxB = preyCandidates[i].index;
        const int sidB = soa->speciesIds[idxB];
        if (sidB < 0 || sidB >= static_cast<int>(globalSpeciesParams.size())) {
          continue;
        }
        const SpeciesParams &preyParams = globalSpeciesParams[sidB];
        if (!isHuntable(preyParams)) {
          continue; // 警戒距離が0の種は捕食者を恐れない。
        }
        const float alertRadius = preyParams.predatorAlertRadius;
        const float alertRadiusSq = alertRadius * alertRadius;

        const glm::vec3 fromPredator = soa->positions[idxB] - predatorPos;
        const float along =
            pathLength2 > 1e-8f
                ? glm::clamp(glm::dot(fromPredator, path) / pathLength2, 0.0f, 1.0f)
                : 0.0f;
        const glm::vec3 toTarget = fromPredator - path * along;
        const float d2 = glm::dot(toTarget, toTarget);
        if (d2 >= alertRadiusSq) {
          continue;
        }
        // 同一点（d2=0）の normalize を避けて NaN 混入を防ぐ。
        if (!(d2 > kSafeNormalizeEps2)) {
          continue;
        }

        // 同じ距離に対する sqrt を二重に呼ばない（ホットパス削減）。
        const float dist = std::sqrt(d2);
        const float invDist = (dist > 0.0f) ? (1.0f / dist) : 0.0f;
        const glm::vec3 escapeDir = toTarget * invDist;
        const float normalizedDistance = dist / alertRadius;
        float escapeStrength =
            glm::clamp(1.0f - normalizedDistance, 0.0f, 1.0f);
        escapeStrength =
            escapeStrength * escapeStrength * (3.0f - 2.0f * escapeStrength);
        const float coreRepulsion =
          1.0f - glm::smoothstep(0.22f, 0.58f, normalizedDistance);
        escapeStrength = glm::clamp(
          escapeStrength + coreRepulsion * 0.85f,
          0.0f,
          1.0f);

        soa->predatorInfluences[idxB] +=
          escapeDir * escapeStrength * (4.5f + coreRepulsion * 4.0f);
        soa->predatorThreats[idxB] =
            std::max(soa->predatorThreats[idxB], escapeStrength);

        const float stressLevel =
          glm::clamp(0.55f + escapeStrength * 0.45f + coreRepulsion * 0.2f,
                 0.0f, 1.0f);
        soa->stresses[idxB] = std::max(soa->stresses[idxB], stressLevel);
      }
    }

    return true;
  };

  bool predatorHandled = applyPredatorSweep(this);
  predatorHandled = applyPredatorSweep(other) || predatorHandled;

  // 異種ユニット間の通常相互作用は、内部ループで sidA != sidB になり全スキップになる。
  // それでも (indices × other->indices) の走査コストだけが残るため、ここで早期returnして潰す。
  // ※捕食者スイープは上で適用済み。
  if (predatorHandled && !indices.empty() && !other->indices.empty()) {
    if (speciesId >= 0 && other->speciesId >= 0 && speciesId != other->speciesId) {
      return;
    }
  }

  // if (!predatorHandled && frameCount % 6 != 0) {
  //   // 再構築頻度でない場合は通常の相互作用をスキップ
  //   return;
  // }

  // 通常の影響処理（非捕食者または通常時）
  if (!indices.empty() && !other->indices.empty()) {
    for (int idxA : indices) {
      glm::vec3 sumVel = glm::vec3(0.00001f);
      glm::vec3 sep = glm::vec3(0.00001f);
      int cnt = 0;
      int sidA = speciesId;
      if (sidA < 0 || sidA >= static_cast<int>(globalSpeciesParams.size())) {
        continue;
      }

      const SpeciesParams &paramsA = globalSpeciesParams[sidA];
      const float cohesionRange = glm::max(paramsA.cohesionRange, 0.0f);
      const float alignmentRange = glm::max(paramsA.alignmentRange, 0.0f);
      const float interRange = glm::max(cohesionRange, alignmentRange);
      if (interRange <= 1e-4f) {
        continue;
      }
      const float interRangeSq = interRange * interRange;
      for (int idxB : other->indices) {
        // 種族IDチェック: 異なる種族同士では群れ行動を行わない
        int sidB = other->buf->speciesIds[idxB];
        if (sidA != sidB) {
          continue; // 異なる種族とは群れ行動しない
        }

        glm::vec3 diff = buf->positions[idxA] - other->buf->positions[idxB];
        float d2 = glm::dot(diff, diff);

        if (d2 < interRangeSq && d2 > 1e-4f) {
          float d = std::sqrt(d2);
          float w = std::max(0.0f, 1.0f - (d / interRange));

          sumVel += other->buf->velocities[idxB] * w;
          sep += (diff / (d2 + 1.0f)) * w;
          ++cnt;
        }
      }
      if (cnt > 0) {
        const float predatorThreat =
            glm::clamp(buf->predatorThreats[idxA], 0.0f, 1.0f);

        // 捕食者が近い間は整列を弱め、散開を優先する。
        // - 分離を強めて、捕食者突入時に局所的な“穴”ができやすくする
        // predatorThreat は距離由来で即応性が高い（stress より先に上がりやすい）ため優先する。
        // ただし「群れが大きいほど、少し近い程度では焦らない」ように、閾値を近傍数で動かす。
        const float groupSafety = glm::clamp(float(cnt) / 12.0f, 0.0f, 1.0f);
        const float underThreatThreshold = glm::mix(0.08f, 0.22f, groupSafety);
        const bool isUnderPredatorThreat = predatorThreat > underThreatThreshold;

        buf->accelerations[idxA] +=
          (sumVel / float(cnt) - buf->velocities[idxA]) *
          (paramsA.alignment * (isUnderPredatorThreat ? 0.4f : 1.0f));
        // 捕食者が近いほど分離を強め、局所密度を素早く下げる。
        const float separationBoost = isUnderPredatorThreat ? (1.0f + predatorThreat * 2.0f) : 1.0f;
        buf->accelerations[idxA] += sep * (paramsA.separation * separationBoost);
      }
    }
  }
}

/**
 * 再帰的にユニット内の Boid の動きを更新する。
 *
 * @param dt 時間ステップ
 *
 * 処理内容:
 * - **最下位層の場合**:
 *   - 各 Boid の加速度を初期化。
 *   - 分離、整列、凝集ルールを適用して加速度を計算。
 *   - 最大速度、最小速度、最大旋回角を考慮して速度を更新。
 *   - Boid の位置を更新。
 * - **中間ノードの場合**:
 *   - 再帰的に子ノードを処理。
 *   - 子ノードの結果（中心、平均速度など）を親ノードに伝搬。
 *
 * 使用例:
 * - 階層構造内で各ユニットの Boid の動きを更新する際に使用。
 */
void BoidUnit::updateRecursive(float dt, int interactionSlice,
                               int interactionSlices) {
  using PhaseClock = std::chrono::steady_clock;
  BoidSimulation &simulation = simulationFor(this);
  const auto &globalSpeciesParams =
      simulation.getSpeciesParamsList();
  constexpr float kCalmingRate = 0.05f; // 怖い思いをした魚が落ち着く速さ (1/sim sec)
  const TimeStepResponse timeStepResponse{
      alphaForSimulationStep(0.45f, dt),
      retentionForSimulationStep(0.7f, dt),
      alphaForSimulationStep(0.25f, dt),
      kCalmingRate * dt};
  const bool updateInteraction = dt > 0.0f;
  const float interactionElapsedDt = dt * static_cast<float>(interactionSlices);
  const float interactionStressRiseBlend =
      alphaForSimulationStep(0.25f, interactionElapsedDt);
  frameCount++;

  // 無限再帰防止: 簡単なカウンター方式
  static int callCount = 0;
  callCount++;

  if (callCount > 10000) {
    callCount = 0; // リセット
    return;        // 過度な再帰を防止
  }

  // ----------------------------------------------
  // 並列化の基本方針
  // ----------------------------------------------
  // 対象rangeを小さなチャンクに分け、少数タスクで処理する。
  // - タスク/ future の発行が細かすぎると、待機・同期のオーバーヘッドが支配的になりやすい。
  auto &pool = getThreadPool();
  static std::vector<std::future<void>> asyncTasks;
  asyncTasks.clear();
  asyncTasks.reserve(16);

  const std::size_t maxTasks = simulationTaskLimit();

  auto runParallelRanges = [&](std::size_t total, int parallelPhase,
                               auto &&fn) {
    using Fn = std::decay_t<decltype(fn)>;
    Fn fnCopy = std::forward<decltype(fn)>(fn);
    if (total == 0) {
      return;
    }
    const std::size_t taskCount = std::min<std::size_t>(maxTasks, total);
    // worker 数と仕事の分割数を分離する。少数の大rangeを固定で担当すると、
    // 重い仕事が同じrangeへ偏ったframeで他workerが先に待機してしまう。
    // 各consumerが共有counterから小rangeを順次取得し、処理内容は変えずに
    // 最後まで仕事を融通できるようにする。
    constexpr std::size_t kChunksPerTask = 12;
    const std::size_t targetChunks = taskCount * kChunksPerTask;
    const std::size_t chunk =
        taskCount == 1 ? total : (total + targetChunks - 1) / targetChunks;
    std::atomic<std::size_t> next{0};
    std::array<double, 8> taskMilliseconds{};
    const bool measureTasks = simulation.isParallelTimingEnabled() &&
                              parallelPhase >= 0;

    const auto runTask = [&](std::size_t taskIndex) {
      const auto start =
          measureTasks ? PhaseClock::now() : PhaseClock::time_point{};
      for (;;) {
        const std::size_t begin =
            next.fetch_add(chunk, std::memory_order_relaxed);
        if (begin >= total) {
          break;
        }
        fnCopy(begin, std::min(total, begin + chunk));
      }
      if (measureTasks) {
        taskMilliseconds[taskIndex] =
            std::chrono::duration<double, std::milli>(PhaseClock::now() - start)
                .count();
      }
    };

    asyncTasks.clear();
    // 1 consumer は現在スレッドで実行し、残りだけ enqueue する。
    for (std::size_t t = 1; t < taskCount; ++t) {
      asyncTasks.emplace_back(pool.enqueue([&, t] { runTask(t); }));
    }

    runTask(0);

    for (auto &f : asyncTasks) {
      f.get();
    }
    asyncTasks.clear();
    if (measureTasks) {
      simulation.recordParallelTimings(parallelPhase, taskMilliseconds.data(),
                                       taskCount);
    }
  };

  // ----------------------------------------------
  // 第一段階: acceleration を計算
  // ----------------------------------------------
  // 毎フレームの確保/解放を避けるために static で再利用する。
  // updateRecursive 自体がスレッドセーフでない（callCount が static）のため、ここも同様に割り切る。
  static std::vector<BoidUnit *> leafUnits;
  static std::vector<BoidUnit *> internalUnits;
  static std::vector<BoidUnit *> predatorLeafUnits;
  // 魚は1stepに体長の数分の1しか動かないので、境界は相互作用が一巡するごとに更新する。
  const bool updatesBounds = interactionSlice == 0;
  leafUnits.clear();
  internalUnits.clear();
  predatorLeafUnits.clear();
  if (leafUnits.capacity() < 512) {
    leafUnits.reserve(512);
  }
  if (predatorLeafUnits.capacity() < 8) {
    predatorLeafUnits.reserve(8);
  }
  if (internalUnits.capacity() < 512) {
    internalUnits.reserve(512);
  }

  const auto treeTraversalStart = PhaseClock::now();
  std::stack<BoidUnit *, std::vector<BoidUnit *>> stack;
  if (updatesBounds) stack.push(this);

  while (!stack.empty()) {
    BoidUnit *current = stack.top();
    stack.pop();
    if (!current) {
      continue;
    }

    if (current->isBoidUnit()) {
      leafUnits.push_back(current);
      const int sid = current->speciesId;
      if (sid >= 0 && sid < static_cast<int>(globalSpeciesParams.size()) &&
          globalSpeciesParams[sid].isPredator) {
        predatorLeafUnits.push_back(current);
      }
      continue;
    }

    internalUnits.push_back(current);

    const size_t childrenSize = current->children.size();
    BoidUnit **childrenData = current->children.data();
    for (size_t i = 0; i < childrenSize; ++i) {
      stack.push(childrenData[i]);
    }

    // NOTE:
    // 非捕食者の群れ相互作用は computeBoidInteraction() 側で
    // leaf内近傍 + 外部近傍(SpatialIndex) を統合して計算している。
    // ここで applyInterUnitInfluence() も併用すると、凝集/整列/分離が
    // 二重に加算され「中心へ引っ張られる」「処理が二重に見える」原因になり得るため、
    // 非捕食者ペア処理は行わない。
  }

  // interaction中のSpatialIndexは読み取り専用にする。
  // 以前は各workerがleaf境界を書き換えながら別workerがtree queryで読んでおり、
  // 実行順によって検索結果が変わり得た。leaf境界を先に確定し、子から親の順で
  // 内部境界を再計算してからinteractionへ進む。
  const auto updateLeafBounds = [&](std::size_t begin, std::size_t end) {
    for (std::size_t i = begin; i < end; ++i) {
      if (leafUnits[i]) {
        leafUnits[i]->computeBoundingSphere();
      }
    }
  };
  if (simulation.isUnitSimpleDensityRequested()) {
    // debug density bufferは必要に応じてresizeされるため、この経路だけ逐次更新する。
    updateLeafBounds(0, leafUnits.size());
  } else {
    runParallelRanges(leafUnits.size(), -1, updateLeafBounds);
  }
  for (auto it = internalUnits.rbegin(); it != internalUnits.rend(); ++it) {
    if (*it) {
      (*it)->computeBoundingSphere();
    }
  }
  simulation.recordPhaseTiming(
      BoidSimulation::Phase::TreeTraversal,
      std::chrono::duration<double, std::milli>(PhaseClock::now() -
                                                treeTraversalStart)
          .count());

  // leaf の相互作用（高コスト）は、群れを分けて数stepで一巡させる。毎stepの重さが揃う。
  // 今回計算しない魚は直前の acceleration を保持し、kinematicsだけを通常dtで進める。
  const auto interactionStart = PhaseClock::now();
  if (updateInteraction) {
    static std::vector<SpatialGroup> interactionGroups;
    interactionGroups.clear();
    simulation.forEachGroup([&](const SpatialGroup &group) {
      interactionGroups.push_back(group);
    });
    // 旧leaf列挙のLIFO順に合わせ、空間順の処理順序を維持する。
    std::reverse(interactionGroups.begin(), interactionGroups.end());
    if (interactionSlice == 0) {
      collectSchoolMass(interactionGroups, globalSpeciesParams);
    }
    // 並びは空間順なので、近くの魚どうしは同じstepで計算され、警戒の伝わる速さが変わらない。
    const std::size_t groupCount = interactionGroups.size();
    const std::size_t sliceBegin = groupCount * interactionSlice / interactionSlices;
    const std::size_t sliceEnd = groupCount * (interactionSlice + 1) / interactionSlices;
    runParallelRanges(sliceEnd - sliceBegin, 0,
                      [&](std::size_t begin, std::size_t end) {
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
      InteractionDiagnostics diagnostics;
#endif
      for (std::size_t i = begin; i < end; ++i) {
        const SpatialGroup &group = interactionGroups[sliceBegin + i];
        for (std::size_t index = 0; index < group.count; ++index) {
          buf->accelerations[group.indices[index]] = glm::vec3(0.0f);
        }
        computeBoidInteraction(group, interactionElapsedDt,
                               interactionStressRiseBlend
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
                               , &diagnostics
#endif
        );
      }
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
      simulation.mergeInteractionDiagnostics(diagnostics);
#endif
    });
  }
  simulation.recordPhaseTiming(
      BoidSimulation::Phase::ComputeBoidInteraction,
      std::chrono::duration<double, std::milli>(PhaseClock::now() -
                                                interactionStart).count(),
      updateInteraction ? 1 : 0);

  // 捕食者の影響は「ペアごと」だと冗長なので、捕食者ユニットごとに一回だけ実行。
  // 捕食者数は少数が前提のため、ここは敢えて逐次実行してデータ競合も避ける。
  const auto predatorStart = PhaseClock::now();
  const bool sweepPredators = updateInteraction && interactionSlice == 0;
  if (sweepPredators) {
    for (BoidUnit *pred : predatorLeafUnits) {
      if (!pred) {
        continue;
      }
      // predator sweep は相手ユニットと無関係に SpatialIndex で獲物を列挙する。
      // self-self を渡すと通常相互作用まで走り得るため、内部ノード（this）を相手にして
      // スイープだけを確実に実行する。
      pred->applyInterUnitInfluence(this, interactionElapsedDt);
    }
  }
  simulation.recordPhaseTiming(
      BoidSimulation::Phase::Predator,
      std::chrono::duration<double, std::milli>(PhaseClock::now() -
                                                predatorStart)
          .count(),
      sweepPredators && !predatorLeafUnits.empty() ? 1 : 0);

  // ----------------------------------------------
  // 第二段階: 位置と速度を更新
  // ----------------------------------------------
  const auto kinematicsStart = PhaseClock::now();
  runParallelRanges(buf->positions.size(), 1,
                    [&](std::size_t begin, std::size_t end) {
    for (std::size_t i = begin; i < end; ++i) {
      updateBoidKinematics(this, static_cast<int>(i), dt, timeStepResponse);
    }
  });
  simulation.recordPhaseTiming(
      BoidSimulation::Phase::Kinematics,
      std::chrono::duration<double, std::milli>(PhaseClock::now() -
                                                kinematicsStart)
          .count());

  // 関数終了時にカウンターをリセット
  callCount--;
}
inline float BoidUnit::easeOut(float t) {
  // イージング関数 (ease-out)
  return t * t * (3.0f - 2.0f * t);
}
/**
 * ユニット内の各Boidについて近傍Boidとの相互作用を計算し、加速度を更新する。
 *
 * 機能:
 * - 動的近傍管理（cohesionMemories, activeNeighbors）
 * - 群れの3要素（分離・整列・凝集）に基づく加速度計算
 * - Fast-start吸引制御による群れの縁での強制凝集
 * - 捕食者の追跡ターゲット選択と更新
 */
void BoidUnit::computeBoidInteraction(const SpatialGroup &group,
                                      float elapsedDt,
                                      float stressRiseBlend
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
                                      , InteractionDiagnostics *diagnostics
#endif
) {
  BoidSimulation &simulation = simulationFor(this);
  const bool sampleLocality = simulation.isLocalitySamplingEnabled();
  const auto &globalSpeciesParams = simulation.getSpeciesParamsList();
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
#define BOIDS_DIAG_INCREMENT(field) do { if (diagnostics) { ++diagnostics->field; } } while (false)
#endif
  const int globalFrame = simulation.getFrameCount();
  const uint64_t interactionUpdateCount =
      simulation.getInteractionUpdateCount();
  const uint32_t worldSeed = simulation.getRandomSeed();

  int gIdx = 0;
  glm::vec3 pos;
  glm::vec3 vel;
  int sid = -1;
  auto rand_range = [&](int max_val, uint32_t salt) -> int {
    if (max_val <= 0) {
      return 0;
    }
    uint32_t x = worldSeed ^ salt;
    x ^= x >> 16;
    x *= 0x7feb352dU;
    x ^= x >> 15;
    x *= 0x846ca68bU;
    x ^= x >> 16;
    return static_cast<int>(x % static_cast<uint32_t>(max_val));
  };

  // 近傍記憶の期限(τ)を個体ごとに少しずらすための軽量ハッシュ。
  // 同じτで一斉に記憶が切れると、近傍集合が同時に入れ替わり
  // “群れ全体が急に同じ向きへ旋回する”挙動が出やすい。
  auto hash01 = [&](uint32_t x) -> float {
    x ^= x >> 16;
    x *= 0x7feb352dU;
    x ^= x >> 15;
    x *= 0x846ca68bU;
    x ^= x >> 16;
    // 下位24bitを0..1へ（WASMでも十分軽量）
    return float(x & 0x00ffffffU) * (1.0f / 16777215.0f);
  };

  // -----------------------------------------------
  // 事前計算しておく定数／準備
  // -----------------------------------------------
  // 非ゼロ判定用イプシロン
  constexpr float EPS =
      1e-8f; // 候補距離を入れてソート/部分ソートするための領域
  // thread_local で確保コストを抑えつつ再利用。上限超過時は後段で縮小する。
  static thread_local std::vector<std::pair<float, int>> candidates;
  static thread_local std::vector<int> predatorTargetCandidates;
  // SpatialIndex（球クエリ）から「ユニット外」の近傍を補うための一時バッファ。
  // 既存の activeNeighbors/cohesionMemories は leaf 内 index 前提なので、
  // 外部近傍はフレーム内の加速度計算にのみ利用し、メモリ構造は崩さない。
  static thread_local std::vector<int> externalNeighbors;
  if (candidates.capacity() < group.count) {
    candidates.reserve(group.count);
  }

  const int leafSpeciesId = group.speciesId;
  const int localGroupId = group.id;
  const int *localIndices = group.indices;
  const std::size_t localCount = group.count;
  // -----------------------------------------------
  // 種族ごとに一定な値は先に計算して使い回す
  // -----------------------------------------------
  // NOTE:
  // - computeBoidInteraction は N 個体ぶん繰り返すため、三角関数や sqrt を1回でも減らすと効く。
  // - leaf は同種族で構成される前提（異種 merge は禁止済み）なので、ここでホイストする。
  const SpeciesParams &leafParams = globalSpeciesParams[leafSpeciesId];
  const float leafCohesionRange = leafParams.cohesionRange;
  const float leafViewRange = glm::max(leafCohesionRange, 0.0f);
  const float leafViewRangeSq = leafViewRange * leafViewRange;
  const float halfFovRad = glm::radians(leafParams.fieldOfViewDeg * 0.5f);
  const float leafCosHalfFovSq = std::cos(halfFovRad) * std::cos(halfFovRad);
  const float leafCosHalfFov = std::cos(halfFovRad);
  // 視野角が180度を超える種は、後方の死角だけを除いて見える。
  const auto isInView = [&](float forwardDistance, float distanceSq) {
    const float limitSq = leafCosHalfFovSq * distanceSq;
    return leafCosHalfFov >= 0.0f
               ? forwardDistance > 0.0f &&
                     forwardDistance * forwardDistance >= limitSq
               : forwardDistance >= 0.0f ||
                     forwardDistance * forwardDistance <= limitSq;
  };
  const float leafHeadAbs = std::abs(leafParams.bodyHeadLength);
  const float leafTailAbs = std::abs(leafParams.bodyTailLength);
  const float leafRadiusAbs = std::max(leafParams.bodyRadius, 0.0f);
  const float leafBodySpan = leafHeadAbs + leafTailAbs;
  float leafCloseCheckRange =
      0.5f * (leafBodySpan + leafBodySpan) +
      (leafRadiusAbs + leafRadiusAbs);
  leafCloseCheckRange =
      glm::max(leafCloseCheckRange, leafRadiusAbs + leafRadiusAbs);
  const float leafCloseCheckRangeSq =
      leafCloseCheckRange * leafCloseCheckRange;
  float leafSeparationRange = leafParams.separationRange;
  if (leafSeparationRange <= 1e-4f) {
    const float bodyDiameter = std::max(leafRadiusAbs * 2.0f, 0.0f);
    leafSeparationRange = glm::max(bodyDiameter, leafBodySpan);
  }
  const float leafBaseCohesionStrength =
      glm::max(leafParams.cohesion, 0.0f);
  const float leafTau = leafParams.tau;
  const SimulationTuningParams &tuning = gSimulationTuning;
  float groupAnxiety = 0.0f;
  for (std::size_t index = 0; index < localCount; ++index) {
    groupAnxiety += buf->stresses[localIndices[index]];
  }
  groupAnxiety /= static_cast<float>(std::max<std::size_t>(localCount, 1));
  const Companions companions = lookAround(
      group, leafCohesionRange, tuning.schoolSightRange, leafParams.schoolSize,
      groupAnxiety);
  const glm::vec3 seenSchoolCenter = companions.center;
  // 遊泳域の端では、個体ごとではなく見えている仲間のまとまりごとに向きを変える。
  glm::vec3 boundarySteer(0.0f);
  const float boundaryDistance = glm::length(seenSchoolCenter);
  if (tuning.softBoundaryRadius > 0.0f &&
      boundaryDistance > tuning.softBoundaryStart) {
    boundarySteer =
        seenSchoolCenter *
        (-tuning.softBoundarySteer / boundaryDistance *
         glm::smoothstep(tuning.softBoundaryStart,
                         glm::max(tuning.softBoundaryRadius,
                                  tuning.softBoundaryStart + 1e-3f),
                         boundaryDistance));
  }
  // 別の種とは混ざらず、すれ違うように避ける。
  constexpr float kOtherSpeciesSteer = 8.0f;
  const glm::vec3 avoidSteer = companions.avoidance * kOtherSpeciesSteer;

  for (std::size_t index = 0; index < localCount; ++index) {
    // -------------------------------------------------------
    // 1. 初期化フェーズ
    //    - 対象 Boid のグローバルインデックスと位置・速度を取得
    // -------------------------------------------------------
    gIdx = localIndices[index];
    sid = leafSpeciesId;
    const int stableId = buf->ids[gIdx];
    pos = buf->positions[gIdx];
    vel = buf->velocities[gIdx];
    const SpeciesParams &selfParams = globalSpeciesParams[sid];
    if (!selfParams.isPredator) {
      buf->predatorRestTimers[gIdx] = 0.0f;
      buf->predatorChaseTimers[gIdx] = 0.0f;
    }
    const float baseCohesionStrength = leafBaseCohesionStrength;
    // 追跡している群れのうち最も近いものへ、近傍が薄い魚ほど強く引かれる。
    // 群れの外縁から離れた魚は関連付けず、遠くの別の群れへは引かない。
    glm::vec3 schoolPull(0.0f);
    float schoolDistance = 0.0f;
    if (!selfParams.isPredator) {
      const auto *schools = simulation.getSpeciesSchoolClusters(sid);
      const BoidSimulation::SpeciesSchoolCluster *nearest = nullptr;
      float nearestDistanceSq = std::numeric_limits<float>::max();
      if (schools) {
        for (const auto &school : *schools) {
          if (!school.active || school.weight < 0.25f ||
              simulation.getSimulationTimeSeconds() -
                      school.lastUpdateTimeSeconds > 0.75f) {
            continue;
          }
          const float distanceSq = glm::distance2(school.center, pos);
          if (distanceSq < nearestDistanceSq) {
            nearestDistanceSq = distanceSq;
            nearest = &school;
          }
        }
      }
      if (nearest) {
        schoolDistance = glm::sqrt(nearestDistanceSq);
        const float radius = glm::max(nearest->radius, 1.0f);
        const float reach =
            1.0f - glm::smoothstep(radius, radius + leafCohesionRange + 1e-3f,
                                   schoolDistance);
        const float confidence =
            glm::smoothstep(0.1f, 0.5f, nearest->trackingConfidence);
        // 水平に戻ろうとする種ほど、上下より水平に引かれる。
        glm::vec3 inward = nearest->center - pos;
        inward.y *= 1.0f - glm::clamp(selfParams.horizontalTorque * 30.0f, 0.0f, 1.0f);
        schoolPull = safeNormalizeOr(inward, glm::vec3(0.0f)) *
                     (selfParams.schoolCohesion * reach * confidence *
                      glm::smoothstep(0.15f, 2.0f, schoolDistance));
      }
    }
    // 恐怖は、仲間に囲まれるとすぐ収まり、孤立している間は続く (社会的緩衝)。
    constexpr float kReassuringRate = 0.8f; // 囲まれた魚が落ち着く速さ (1/sim sec)
    buf->stresses[gIdx] = glm::max(
        buf->stresses[gIdx] - kReassuringRate * elapsedDt *
                                  (1.0f - glm::smoothstep(0.35f, 0.75f, companions.oneSided)),
        0.0f);
    // はぐれた魚と、怖い思いをして孤立した魚は、仲間のいる方へ急いで戻る。
    constexpr float kRegroupPull = 6.0f; // 怖い思いをした魚が仲間に引かれる強さ (普段比)
    const glm::vec3 homing =
        companions.toward *
        (selfParams.schoolCohesion *
         glm::max(companions.isolation,
                  kRegroupPull * buf->stresses[gIdx] * companions.longing));
    const glm::vec3 heading = safeNormalizeOr(vel, glm::vec3(0.0f));
    const auto schoolCohesionAt = [&](float fullness) {
      // 近くに仲間がいても、片側にしかいなければ群れの端なので中へ引かれる。
      constexpr float kDensePull = 0.1f; // 仲間に囲まれた魚に残る引力
      constexpr float kEdgePull = 0.3f;  // 群れの端の魚の引力
      const float dense = glm::max(
          kDensePull, kEdgePull * glm::smoothstep(0.15f, 0.5f, companions.oneSided));
      const float sparse = 1.0f - glm::smoothstep(0.25f, 0.75f, fullness);
      return turnToward(
          homing + schoolPull * (companions.longing * glm::mix(dense, 1.0f, sparse)),
          heading);
    };
    buf->accelerations[gIdx] += turnToward(boundarySteer, heading) + avoidSteer;
    // 近接回避は距離ベースの軽量反発で扱う。
    // - 近傍ごとの高コスト計算や、相手状態の更新は避けて並列性を保つ。
    float threatLevel = glm::clamp(buf->predatorThreats[gIdx], 0.0f, 1.0f);
    const float viewRangeSq = leafViewRangeSq;

    candidates.clear();
    if (globalSpeciesParams[sid].isPredator) {
      // 毎フレーム更新される簡易フェーズ用のベクトルをリセット
      buf->predatorApproachDirs[gIdx] = glm::vec3(0.0f);
      // 捕食者の追跡/休憩サイクルを管理する
      int &tgtIdx = buf->predatorTargetIndices[gIdx];
      float &tgtTime = buf->predatorTargetTimers[gIdx];
      float &restTimer = buf->predatorRestTimers[gIdx];
      float &chaseTimer = buf->predatorChaseTimers[gIdx];
      if (restTimer > 0.0f) {
        restTimer = glm::max(restTimer - elapsedDt, 0.0f);
      }
      const bool predatorOnBreak = restTimer > 0.0f;

      if (predatorOnBreak) {
        tgtIdx = -1;
        tgtTime = 0.0f;
        chaseTimer = 0.0f;
      } else {
        // スレッドごとにバッファを共有して動的確保コストを抑える
        // 毎フレームクールダウンを減算（ターゲット消失時も進行）
        tgtTime -= elapsedDt;
        const float targetSearchRadius = glm::max(
            simulation.getMaxPredatorAlertRadius() *
                kPredatorTargetSearchAlertScale,
            kPredatorCaptureDistance * 2.0f);
        const float maxChaseDistance =
            targetSearchRadius * kPredatorTargetKeepScale;
        // ターゲットは「時間切れ」だけでなく「範囲外」「不正インデックス」でも再選択する。
        // これが無いと、獲物が遠方へ逃げた後も tau が切れるまで延々追い続け、
        // “追う対象が固定されているように見える”挙動になりやすい。
        const int boidCount = static_cast<int>(buf->positions.size());
        bool targetInvalid = (tgtIdx < 0) || (tgtIdx >= boidCount) || (tgtTime <= 0.0f);
        if (!targetInvalid) {
          const int tgtSpecies = buf->speciesIds[tgtIdx];
          if (tgtSpecies < 0 ||
              tgtSpecies >= static_cast<int>(globalSpeciesParams.size()) ||
              !isHuntable(globalSpeciesParams[tgtSpecies])) {
            targetInvalid = true;
          }
        }
        if (!targetInvalid) {
          const glm::vec3 diff = buf->positions[tgtIdx] - pos;
          const float distSq = glm::dot(diff, diff);
          if (distSq > maxChaseDistance * maxChaseDistance) {
            targetInvalid = true;
          }
        }
        if (targetInvalid) {
          tgtIdx = -1;
          predatorTargetCandidates.clear();
          if (predatorTargetCandidates.capacity() < kPredatorCacheLimit) {
            predatorTargetCandidates.reserve(kPredatorCacheLimit);
          }
          const BoidSimulation::SpeciesCluster *targetCluster = nullptr;
          int targetClusterSpecies = -1;
          float bestAttraction = 0.0f;
          const float simulationTime = simulation.getSimulationTimeSeconds();

          // 近くて大きい獲物のまとまりほど惹かれて接近する。
          // 個体候補の平均ではなく既存のクラスター中心を使うため、
          // 遠方の外れ個体に接近方向を引っ張られない。
          for (int preySid = 0;
               preySid < static_cast<int>(globalSpeciesParams.size());
               ++preySid) {
            if (!isHuntable(globalSpeciesParams[preySid])) {
              continue;
            }
            const auto *clusters = simulation.getSpeciesClusters(preySid);
            if (!clusters) {
              continue;
            }
            for (const auto &cluster : *clusters) {
              if (!cluster.active ||
                  cluster.weight < kPredatorTargetClusterMinWeight ||
                  simulationTime - cluster.lastUpdateTimeSeconds >
                      kPredatorTargetClusterMaxAge) {
                continue;
              }
              const glm::vec3 diff = cluster.center - pos;
              const float distSq = glm::dot(diff, diff);
              const float attraction = cluster.weight / glm::max(distSq, 1.0f);
              if (attraction > bestAttraction) {
                bestAttraction = attraction;
                targetCluster = &cluster;
                targetClusterSpecies = preySid;
              }
            }
          }

          if (targetCluster) {
            buf->predatorApproachDirs[gIdx] = targetCluster->center - pos;

            // 小クラスターへ近づいた捕食者だけが、周囲の魚を個体追跡する。
            // 探索半径は獲物の警戒距離から作り、固定の100m探索を避ける。
            constexpr std::size_t kPredatorCandidateLimit = 256;
            const float clusterMembershipRadius =
                glm::max(targetCluster->radius, 1.0f) +
                glm::max(globalSpeciesParams[targetClusterSpecies].cohesionRange,
                         0.0f);
            const float clusterMembershipRadiusSq =
                clusterMembershipRadius * clusterMembershipRadius;
            spatial_query::forEachBoidInSphereLimited(
                simulation, pos, targetSearchRadius, kPredatorCandidateLimit,
                [&](int candidateIdx, int groupId) {
                  if (groupId == localGroupId || candidateIdx == gIdx ||
                      buf->speciesIds[candidateIdx] != targetClusterSpecies) {
                    return;
                  }
                  const glm::vec3 clusterDiff =
                      buf->positions[candidateIdx] - targetCluster->center;
                  if (glm::dot(clusterDiff, clusterDiff) >
                      clusterMembershipRadiusSq) {
                    return;
                  }
                  predatorTargetCandidates.push_back(candidateIdx);
                });
          }

          if (!predatorTargetCandidates.empty()) {
            const int pick = rand_range(
                static_cast<int>(predatorTargetCandidates.size()),
                uint32_t(stableId) * 747796405u +
                    uint32_t(globalFrame) * 2891336453u);
            tgtIdx = predatorTargetCandidates[pick];
            tgtTime = globalSpeciesParams[sid].tau;
          } else {
            // クラスターへ接近中、または局所範囲に対象がいない場合は次フレームに再試行する。
            tgtTime = 0.0f;
          }
        }

        if (tgtIdx >= 0) {
          chaseTimer += elapsedDt;

          // “食べた/捕まえた”の近似：一定距離まで近づいたら即終了して離脱に移る。
          // 厳密な衝突判定ではなく、見た目のフェーズ切替を優先。
          {
            const glm::vec3 diff = buf->positions[tgtIdx] - pos;
            const float distSq = glm::dot(diff, diff);
            if (distSq <=
                kPredatorCaptureDistance * kPredatorCaptureDistance) {
              const float restBase = glm::clamp(
                  globalSpeciesParams[sid].tau * kPredatorRestScale,
                  kPredatorRestMin, kPredatorRestMax);
              const float restNoise = hash01(
                  uint32_t(stableId) * 1664525u +
                  uint32_t(globalFrame) * 1013904223u);
              restTimer = restBase * glm::mix(0.7f, 1.3f, restNoise);
              chaseTimer = 0.0f;
              // 離脱方向を「獲物中心から離れる」へ寄せる
              buf->predatorDisengageDirs[gIdx] = -diff;
              tgtIdx = -1;
              tgtTime = 0.0f;
            }
          }

          const float chaseLimit = glm::clamp(
              globalSpeciesParams[sid].tau * kPredatorChaseScale,
              kPredatorChaseMin, kPredatorChaseMax);
          if (chaseTimer >= chaseLimit) {
            const float restBase = glm::clamp(
                globalSpeciesParams[sid].tau * kPredatorRestScale,
                kPredatorRestMin, kPredatorRestMax);
            const float restNoise = hash01(
                uint32_t(stableId) * 1664525u + uint32_t(globalFrame) * 1013904223u);
            restTimer = restBase * glm::mix(0.7f, 1.3f, restNoise);
            chaseTimer = 0.0f;
            // 離脱方向は「現在の獲物方向と逆」にして、群れの外へ抜ける見た目を作る
            {
              const glm::vec3 diff = buf->positions[tgtIdx] - pos;
              buf->predatorDisengageDirs[gIdx] = -diff;
            }
            tgtIdx = -1;
            tgtTime = 0.0f;
          }
        } else {
          // 追跡していない時間は徐々に疲労を解消して次の追跡を延長しやすくする
          chaseTimer = glm::max(chaseTimer - elapsedDt * 0.35f, 0.0f);
        }
      }
    }

    // -------------------------------------------------------
    // 2. 時間更新と古くなった記憶の無効化
    //    - 使用中slotのcohesionMemories > 0 のものは時間を加算
    //    - tau を超えたら 0 に戻してビットをクリア
    //    - activeCount には有効な隣接 Boid 数を数える
    // -------------------------------------------------------
    // SOA バッファの境界確認
    if (gIdx < 0 ||
        gIdx >= static_cast<int>(buf->neighborCounts.size()) ||
        static_cast<std::size_t>(gIdx + 1) >= buf->neighborOffsets.size()) {
      // 境界を超えた場合はスキップ
      continue;
    }

    const std::size_t neighborBegin = buf->neighborOffsets[gIdx];
    const std::size_t neighborEnd = buf->neighborOffsets[gIdx + 1];
    const int neighborSlotLimit = static_cast<int>(neighborEnd - neighborBegin);
    const int maxNeighbors = glm::clamp(globalSpeciesParams[sid].maxNeighbors, 0,
                      neighborSlotLimit);
    uint8_t &neighborCountRef = buf->neighborCounts[gIdx];
    int activeCount = std::min<int>(neighborCountRef, maxNeighbors);
    auto *neighborEntries = buf->neighborEntries.data() + neighborBegin;
    std::array<float, 32> memoryFades;
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
    BOIDS_DIAG_INCREMENT(boidsProcessed);
#endif

    auto eraseNeighborAt = [&](int entryIndex) {
      for (int move = entryIndex + 1; move < activeCount; ++move) {
        neighborEntries[move - 1] = neighborEntries[move];
      }
      --activeCount;
    };

    for (int entryIndex = 0; entryIndex < activeCount;) {
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
      BOIDS_DIAG_INCREMENT(cachedEntriesValidated);
#endif
      auto &entry = neighborEntries[entryIndex];
      const int cachedNeighbor = entry.index;
      if (cachedNeighbor < 0 ||
          cachedNeighbor >= static_cast<int>(buf->positions.size()) ||
          cachedNeighbor == gIdx || buf->speciesIds[cachedNeighbor] != sid) {
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
        BOIDS_DIAG_INCREMENT(cachedEntriesRemoved);
#endif
        eraseNeighborAt(entryIndex);
        continue;
      }

      entry.age += elapsedDt;

      // 記憶の寿命は完全に一律にせず、個体・スロットごとに微小ジッタを入れる。
      // これにより近傍の入れ替わりが分散し、全体の急旋回を抑える。
      const float baseTau = globalSpeciesParams[sid].tau;
      const float tauJitter =
          baseTau * (0.85f + 0.30f * hash01(uint32_t(stableId) * 1664525u + uint32_t(entry.slot) * 1013904223u));
      if (entry.age > tauJitter) {
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
        BOIDS_DIAG_INCREMENT(cachedEntriesRemoved);
#endif
        eraseNeighborAt(entryIndex);
        continue;
      }
      memoryFades[entryIndex] =
          tauJitter > 1e-6f
              ? glm::clamp(1.0f - (entry.age / tauJitter), 0.0f, 1.0f)
              : 0.0f;
      ++entryIndex;
    } // -------------------------------------------------------
    neighborCountRef = static_cast<uint8_t>(activeCount);
    // 3. 未登録Boidで最も近い（距離かつ視界内）ものを探索
    //    - activeCount < maxNeighbors のときだけ実行
    //    - 距離判定: distSq < viewRangeSq
    //    - 視界判定: normalized(diff)·normalized(vel) >= cosHalfFov
    // -------------------------------------------------------
    // 速度方向は候補探索が必要な個体だけで計算する。
    const float velLen2 = glm::length2(vel);
    const bool hasVel = (velLen2 > EPS);
    glm::vec3 forward(0.0f);

    if (activeCount < maxNeighbors) {
      if (hasVel) {
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
        BOIDS_DIAG_INCREMENT(forwardNormalizations);
#endif
        forward = vel * (1.0f / glm::sqrt(velLen2));
      }
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
      if (diagnostics) {
        ++diagnostics->leafCandidateSearchBoids;
        diagnostics->leafCandidateSearchStartingActiveSum +=
            static_cast<uint64_t>(activeCount);
        diagnostics->leafCandidateSearchLeafMembersSum +=
            static_cast<uint64_t>(localCount);
        ++diagnostics->candidateSearchStartingActiveHistogram[
            static_cast<std::size_t>(glm::clamp(activeCount, 0, 32))];
        ++diagnostics->candidateSearchLeafSizeHistogram[
            std::min<std::size_t>(localCount, 64)];
      }
#endif

      for (size_t i = 0; i < localCount; ++i) {
        const int gNeighbor = localIndices[i];
        if (gNeighbor == gIdx)
          continue;

#ifdef BOIDS_INTERACTION_DIAGNOSTICS
        BOIDS_DIAG_INCREMENT(leafCandidatesChecked);
#endif
        bool alreadyCached = false;
        for (int entryIndex = 0; entryIndex < activeCount; ++entryIndex) {
          if (neighborEntries[entryIndex].index == gNeighbor) {
            alreadyCached = true;
            break;
          }
        }
        if (alreadyCached)
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
        {
          BOIDS_DIAG_INCREMENT(leafCandidatesAlreadyCached);
          continue;
        }
#else
          continue;
#endif

        glm::vec3 diff = buf->positions[gNeighbor] - pos;
        float distSq = glm::dot(diff, diff);
        if (distSq >= viewRangeSq)
          continue; // 速度ゼロでなければ視界内かどうかを確認（sqrt を避ける版）
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
        BOIDS_DIAG_INCREMENT(leafCandidatesInRange);
#endif
        if (hasVel) {
          // FOV判定: diffDot >= cosHalfFov * |diff|
          // sqrt を避けるために二乗比較へ変形する。
          const float diffDot = glm::dot(forward, diff);
          if (!isInView(diffDot, distSq)) {
            continue;
          }
        }
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
        BOIDS_DIAG_INCREMENT(leafCandidatesInFov);
#endif
        candidates.emplace_back(distSq, gNeighbor);
      }
    } // -------------------------------------------------------
    // 4. 候補リストから最も近いものを選んで登録
    //    - toAdd = maxNeighbors - activeCount
    //    - 部分ソート (nth_element) で上位toAdd件を取得
    // -------------------------------------------------------
    int toAdd = maxNeighbors - activeCount;
    if (toAdd < 0) {
      toAdd = 0;
    }
    auto cacheNeighbor = [&](int globalNeighbor) {
      if (activeCount >= maxNeighbors) {
        return;
      }
      uint32_t usedSlots = 0;
      for (int entryIndex = 0; entryIndex < activeCount; ++entryIndex) {
        usedSlots |= (uint32_t{1} << neighborEntries[entryIndex].slot);
      }
      uint8_t freeSlot = 0;
      while (freeSlot < static_cast<uint8_t>(maxNeighbors) &&
             (usedSlots & (uint32_t{1} << freeSlot)) != 0) {
        ++freeSlot;
      }
      int insertAt = activeCount;
      while (insertAt > 0 && neighborEntries[insertAt - 1].slot > freeSlot) {
        neighborEntries[insertAt] = neighborEntries[insertAt - 1];
        memoryFades[insertAt] = memoryFades[insertAt - 1];
        --insertAt;
      }
      neighborEntries[insertAt] =
          SoABuffers::NeighborEntry{globalNeighbor, elapsedDt, freeSlot};
      const float tauJitter =
          leafTau * (0.85f + 0.30f * hash01(
              uint32_t(stableId) * 1664525u +
              uint32_t(freeSlot) * 1013904223u));
      memoryFades[insertAt] =
          tauJitter > 1e-6f
              ? glm::clamp(1.0f - (elapsedDt / tauJitter), 0.0f, 1.0f)
              : 0.0f;
      ++activeCount;
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
      BOIDS_DIAG_INCREMENT(cacheInserts);
#endif
      neighborCountRef = static_cast<uint8_t>(activeCount);
    };

    if (toAdd > 0 && !candidates.empty()) {
      if ((int)candidates.size() > toAdd) {
        std::nth_element(candidates.begin(), candidates.begin() + toAdd,
                         candidates.end(),
                         [](auto &a, auto &b) { return a.first < b.first; });
        for (int k = 0; k < toAdd; ++k) {
          cacheNeighbor(candidates[k].second);
        }
      } else {
        for (auto &pr : candidates) {
          cacheNeighbor(pr.second);
        }
      }
    }
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
    if (diagnostics && toAdd > 0) {
      ++diagnostics->candidateSearchResultingActiveHistogram[
          static_cast<std::size_t>(glm::clamp(activeCount, 0, 32))];
      if (activeCount < maxNeighbors) {
        ++diagnostics->leafCandidateSearchStillUnderfull;
      }
    }
#endif
    // -------------------------------------------------------
    // 5. 有効なBoidだけで最終的な加速度を計算
    //    - 使用中slotの近傍のみ
    //    - 分離・凝集・整列の力を合算
    //    - 回転トルクで alignment方向へ向ける補正を実行
    // -------------------------------------------------------
    // -------------------------------------------------------
    // 5-A. 近傍不足 Fast-start 吸引制御 (φᵢ = |Lᵢ| / Nu)
    //      - φᵢ < 1 なら吸引 ON, タイマー τ をリセット
    //      - φᵢ = 1 なら τ カウントダウン → 0 で OFF
    // -------------------------------------------------------
    const int neighborCount = activeCount;

    // -------------------------------------------------------
    // 4.5. SpatialIndex（球クエリ）からユニット外の近傍を補う
    // -------------------------------------------------------
    // 目的: ユニット境界で近傍が途切れて「チンダル現象」的な散り方になるのを抑える。
    // 注意: 完全に正しい kNN を保証するものではない（球内列挙+上限）。
    // 性能: 毎フレーム全 Boid で走らせないため、stride で間引き。
    externalNeighbors.clear();
    // ユニット外近傍の補完は、切れ目の対策として有効だがコストが高い。
    // 常時走らせず「かなり近傍が足りない」時だけ、かつフレーム間引きを強める。
    const bool wantsExternal = (neighborCount * 2 < maxNeighbors);
    constexpr int kExternalNeighborStride = 8;
    const bool externalThrottleHit =
        (((interactionUpdateCount + static_cast<uint64_t>(stableId)) %
          kExternalNeighborStride) == 0);
    const bool lostBoid = (neighborCount == 0);
    if (wantsExternal && (externalThrottleHit || lostBoid)) {
      // cohesionRange を基本に、最低限 separationRange も含む半径にする。
      const float queryRadius = glm::max(selfParams.cohesionRange,
                                         glm::max(selfParams.separationRange, 0.0f));
      if (queryRadius > 1e-4f) {
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
        BOIDS_DIAG_INCREMENT(externalQueries);
#endif
        // 近傍が足りない分だけ集めたいが、球内が多いケースに備えて上限を置く。
        const int hardLimit = glm::clamp(maxNeighbors + 8, 8, 24);
        externalNeighbors.reserve(static_cast<std::size_t>(hardLimit));

        spatial_query::forEachBoidInSphereLimited(
          simulation, pos, queryRadius,
            static_cast<std::size_t>(hardLimit),
            [&](int candidateIdx, int groupId) {
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
              BOIDS_DIAG_INCREMENT(externalCandidatesVisited);
#endif
              // leaf 内候補は既存の activeNeighbors で扱うので除外。
              if (groupId == localGroupId) {
                return;
              }
              if (candidateIdx == gIdx) {
                return;
              }
              const int candidateSid = buf->speciesIds[candidateIdx];
              if (candidateSid != sid) {
                return;
              }

              for (int entryIndex = 0; entryIndex < activeCount; ++entryIndex) {
                if (neighborEntries[entryIndex].index == candidateIdx) {
                  return;
                }
              }

              const glm::vec3 diff = buf->positions[candidateIdx] - pos;
              const float distSq = glm::dot(diff, diff);
              if (!(distSq > EPS && distSq < viewRangeSq)) {
                return;
              }

              // 視界判定（速度がゼロに近い場合は無条件許可）
              if (hasVel) {
                const float diffDot = glm::dot(forward, diff);
                if (!isInView(diffDot, distSq)) {
                  return;
                }
              }

              // 重複チェック（外部は最大でも数十なので線形で十分）
              for (int existing : externalNeighbors) {
                if (existing == candidateIdx) {
                  return;
                }
              }

              externalNeighbors.push_back(candidateIdx);
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
              BOIDS_DIAG_INCREMENT(externalCandidatesAccepted);
#endif
            });
      }
    }

    const int externalNeighborCount = static_cast<int>(externalNeighbors.size());
    const int totalNeighborCount = neighborCount + externalNeighborCount;
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
    if (diagnostics) {
      const int histogramIndex = glm::clamp(totalNeighborCount, 0, 32);
      ++diagnostics->neighborCountHistogram[static_cast<std::size_t>(histogramIndex)];
    }
#endif

    if (totalNeighborCount == 0) {
      const glm::vec3 schoolCohesion = schoolCohesionAt(0.0f);
      buf->accelerations[gIdx] += schoolCohesion;
      if (simulation.isBehaviorInspectorTarget(gIdx)) {
        simulation.recordBehaviorInteraction(
            gIdx, glm::vec3(0.0f), glm::vec3(0.0f), glm::vec3(0.0f),
            schoolCohesion, 0, schoolDistance,
            glm::length(schoolCohesion) / glm::max(selfParams.schoolCohesion, 1e-4f));
      }

      continue;
    }

    // phi は「近傍がどれだけ充足しているか」を表す指標。
    // 近傍数が不足している状況を検出し、凝集の補助などに利用する。
    const int phiDenom = std::max(1, maxNeighbors);
    float phi = float(totalNeighborCount) / float(phiDenom);

    if (totalNeighborCount > 0) {
      // 直接検知した捕食者脅威を、このフレームの社会力へ反映する。
      float selfStress = buf->stresses[gIdx];
      float selfThreat = glm::clamp(buf->predatorThreats[gIdx], 0.0f, 1.0f);

      glm::vec3 sumSep = glm::vec3(0.0f);
      glm::vec3 sumAlign = glm::vec3(0.0f);
      glm::vec3 sumCohDir = glm::vec3(0.0f); // 相対ベクトルで凝集を計算
      float wCohSum = 0.0f;                  // 凝集重みの総和
      const float cohesionRange = leafCohesionRange;
      const float cohesionRangeSq = cohesionRange * cohesionRange;
      const float closeCheckRange = leafCloseCheckRange;
      const float closeCheckRangeSq = leafCloseCheckRangeSq;
      const float separationRange = leafSeparationRange;
      const float alarmRelay = gSimulationTuning.alarmRelay;
      float relayedThreat = 0.0f;
      // 警戒した近傍へ強く向きを揃える。逃げる向きは整列を通じて伝わる。
      // alignmentRange より遠い相手の影響は距離に反比例して弱める。
      const auto alignmentWeight = [&](int neighbor, float distance) {
        const float neighborThreat = buf->predatorThreats[neighbor];
        relayedThreat = glm::max(relayedThreat, neighborThreat * alarmRelay);
        return (1.0f + 4.0f * neighborThreat) *
               glm::min(1.0f, selfParams.alignmentRange /
                                  glm::max(distance, 1e-4f));
      };
      int closeNeighborCount = 0;

      // ---- 近傍(leaf内) ----
      for (int entryIndex = 0; entryIndex < activeCount; ++entryIndex) {
        const auto &neighborEntry = neighborEntries[entryIndex];

        // 近傍寄与を記憶年齢でフェードさせ、期限切れの瞬間の急変を抑える。
        // ※activeNeighborsはバイナリだが、力は連続的に落ちる。
        const float memoryFade = memoryFades[entryIndex];

        const int gNeighbor = neighborEntry.index;
        if (gNeighbor < 0 ||
            gNeighbor >= static_cast<int>(buf->positions.size())) {
          continue;
        }
        if (sampleLocality) {
          bool sameCurrentGroup = false;
          for (std::size_t localIndex = 0; localIndex < localCount;
               ++localIndex) {
            if (localIndices[localIndex] == gNeighbor) {
              sameCurrentGroup = true;
              break;
            }
          }
          simulation.recordNeighborIndexDistance(
              sameCurrentGroup ? 0 : 1, gIdx, gNeighbor);
        }
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
        BOIDS_DIAG_INCREMENT(cachedNeighborsAggregated);
        BOIDS_DIAG_INCREMENT(penetrationTests);
#endif
        glm::vec3 diff = buf->positions[gNeighbor] - pos;
        float distSq = glm::dot(diff, diff);
        if (cohesionRangeSq > 0.0f && distSq < cohesionRangeSq) {
          ++closeNeighborCount;
        }
        // 近接反発（軽量版）
        // カプセル最近接は高コストかつ相手への書き込みで競合しやすいので、
        // ここでは距離ベースの反発に簡略化する（自分自身のみに適用）。
        const bool penetrating =
            distSq <= closeCheckRangeSq + 1e-6f && distSq > 1e-12f;
        float dist = 0.0f;
        if (penetrating) {
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
          BOIDS_DIAG_INCREMENT(penetrations);
          BOIDS_DIAG_INCREMENT(neighborDistanceSquareRoots);
#endif
          dist = glm::sqrt(distSq);
          const float penetration = glm::max(closeCheckRange - dist, 0.0f);
          const float penetrationRatio = penetration / glm::max(closeCheckRange, 1e-5f);
          // めり込みが深いほど急激に強くする（魚が重なるのを防ぐ定石）。
          // - 浅い接触では安定性を優先し、過剰反発を避ける
          // - 深いめり込みでは強制的に押し戻す（重なりを残さない）
          float response = penetrationRatio * penetrationRatio;
          response *= response; // 4乗
          // めり込みが深いほど追加で強く押し返す。
          // - 浅い接触: ほぼ影響なし（挙動のガタつき回避）
          // - 深いめり込み: 速やかに解消（重なり残りを抑える）
          // 追加ブーストは penetrationRatio^2 ベースにし、分岐なしで安定させる。
          const float overlapBoost = 1.0f + (penetrationRatio * penetrationRatio) * 3.0f;

          // 係数は速度と separation に応じてスケール。極端な発散は後段の加速度クリップで抑える。
          const float impulse = response * overlapBoost * glm::max(selfParams.separation, 0.02f) *
                                (1.0f + selfParams.maxSpeed) * 18.0f;
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
          if (diagnostics) {
            diagnostics->recordPenetration(penetrationRatio, impulse);
          }
#endif
          buf->accelerations[gIdx] += (diff * (1.0f / dist)) * (-impulse);
        }

        if (distSq <= 1e-4f)
          continue;

        if (!penetrating) {
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
          BOIDS_DIAG_INCREMENT(neighborDistanceSquareRoots);
#endif
          dist = glm::sqrt(distSq);
        }
        float wSep = 0.0f;
        if (separationRange > 1e-4f) {
          wSep = 1.0f - (dist / separationRange);
        }
        wSep = glm::clamp(wSep, 0.0f, 1.0f);
        wSep *= memoryFade;
        sumSep += (diff * wSep) * (-1.0f);

        // 凝集の重み計算：近いほど強い（距離の正規化を反転）
        float t = glm::clamp(dist / cohesionRange, 0.0f, 1.0f);
        float wCoh = 1.0f - t; // 近いほど強い（0=遠い、1=近い）
        wCoh *= memoryFade;

        // 相対ベクトル（diff）を重み付きで加算（世界座標を使わない）
        sumCohDir += diff * wCoh;
        wCohSum += wCoh;

        // alignment も寿命でフェードさせ、近傍入れ替わりの急変を抑える。
        sumAlign += safeNormalizeOr(buf->velocities[gNeighbor], glm::vec3(0.0f)) *
                    (memoryFade * alignmentWeight(gNeighbor, dist));
      }

      // ---- 近傍(ユニット外: SpatialIndex 球検索) ----
      // こちらはメモリ構造を持たないため、フレーム内の力学合算のみ行う。
      for (int gNeighbor : externalNeighbors) {
        if (gNeighbor < 0) {
          continue;
        }
        if (sampleLocality) {
          simulation.recordNeighborIndexDistance(2, gIdx, gNeighbor);
        }
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
        BOIDS_DIAG_INCREMENT(externalNeighborsAggregated);
        BOIDS_DIAG_INCREMENT(penetrationTests);
        BOIDS_DIAG_INCREMENT(neighborDistanceSquareRoots);
#endif
        glm::vec3 diff = buf->positions[gNeighbor] - pos;
        float distSq = glm::dot(diff, diff);
        if (!(distSq > EPS && distSq < viewRangeSq)) {
          continue;
        }
        if (cohesionRangeSq > 0.0f && distSq < cohesionRangeSq) {
          ++closeNeighborCount;
        }

        // 近接反発（外部近傍版）
        // 近傍キャッシュ(leaf内)に入っていない相手でも、重なりだけは確実に排除する。
        const float dist = glm::sqrt(distSq);
        if (distSq <= closeCheckRangeSq + 1e-6f && distSq > 1e-12f) {
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
          BOIDS_DIAG_INCREMENT(penetrations);
#endif
          const float penetration = glm::max(closeCheckRange - dist, 0.0f);
          const float penetrationRatio = penetration / glm::max(closeCheckRange, 1e-5f);
          float response = penetrationRatio * penetrationRatio;
          response *= response; // 4乗
          const float overlapBoost = 1.0f + (penetrationRatio * penetrationRatio) * 3.0f;
          const float impulse = response * overlapBoost * glm::max(selfParams.separation, 0.02f) *
                                (1.0f + selfParams.maxSpeed) * 18.0f;
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
          if (diagnostics) {
            diagnostics->recordPenetration(penetrationRatio, impulse);
          }
#endif
          buf->accelerations[gIdx] += (diff * (1.0f / dist)) * (-impulse);
        }

        float wSep = 0.0f;
        if (separationRange > 1e-4f) {
          wSep = 1.0f - (dist / separationRange);
        }
        wSep = glm::clamp(wSep, 0.0f, 1.0f);
        sumSep += (diff * wSep) * (-1.0f);

        float t = glm::clamp(dist / cohesionRange, 0.0f, 1.0f);
        float wCoh = 1.0f - t;

        sumCohDir += diff * wCoh;
        wCohSum += wCoh;
        sumAlign += safeNormalizeOr(buf->velocities[gNeighbor], glm::vec3(0.0f)) *
                    alignmentWeight(gNeighbor, dist);
      }

      // cohesionRange 内の近傍数で φ を更新し、薄さ検出を即時化する。
      if (phiDenom > 0) {
        float phiNow = float(closeNeighborCount) / float(phiDenom);
        phi = glm::clamp(phiNow, 0.0f, 1.0f);
      } else {
        phi = 1.0f;
      }

      const glm::vec3 schoolCohesion = schoolCohesionAt(phi);

      buf->relayedThreats[gIdx] = relayedThreat;
      // 以降の合成（凝集抑制など）には、直接検知した threat を反映する。
      threatLevel = glm::max(threatLevel, selfThreat);

      // stress は直接検知した threat に滑らかに追従させる。
      // - 直接脅威: applyPredatorSweep が即座に stress を押し上げる
      const float threatDrivenStress =
          glm::clamp(0.4f * selfThreat + 0.6f * selfThreat * selfThreat, 0.0f, 1.0f);
      if (threatDrivenStress > selfStress) {
        const float updatedStress = glm::mix(
            selfStress, threatDrivenStress, stressRiseBlend);
        buf->stresses[gIdx] = updatedStress;
        selfStress = updatedStress;
      }
      // 分離の最終ベクトル
      glm::vec3 totalSeparation = glm::vec3(0.0f);
      float sepLen2 = glm::length2(sumSep);
      if (sepLen2 > EPS) {
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
        BOIDS_DIAG_INCREMENT(forceNormalizations);
#endif
        totalSeparation =
            sumSep * (selfParams.separation /
                      (glm::sqrt(sepLen2) + 0.1f * separationRange));
      }

      // 凝集の最終ベクトル（重みの総和で正規化、原点依存なし）
      glm::vec3 totalCohesion = glm::vec3(0.0f);
      if (wCohSum > EPS) {
        glm::vec3 cohDir = sumCohDir / wCohSum; // 重み付き平均方向
        float cohLen2 = glm::length2(cohDir);
        if (cohLen2 > EPS) {
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
          BOIDS_DIAG_INCREMENT(forceNormalizations);
#endif
          const float edgeFactor =
              1.0f + glm::clamp(1.0f - phi, 0.0f, 1.0f); // 外縁ほど強化
          // 中心に近いほど弱め、目標の周りで振動させない。
          totalCohesion = cohDir * (selfParams.cohesion * edgeFactor /
                                    (glm::sqrt(cohLen2) + separationRange));
        }
      }
      // 整列の最終ベクトル
      // 向きの差に比例させ、揃ったあとは力が残らないようにする。
      glm::vec3 totalAlignment = glm::vec3(0.0f);
      if (glm::length2(sumAlign) > EPS && hasVel) {
        totalAlignment =
            (safeNormalizeOr(sumAlign, glm::vec3(0.0f)) -
             safeNormalizeOr(vel, glm::vec3(0.0f))) *
            selfParams.alignment;
      }

      if (globalSpeciesParams[sid].isPredator) {
        continue;
      }

      // 種単位の移動参照球(envelope)から外れた場合の復帰力は、
      // 「同一speciesで複数の独立した群れ」を作ると、全群れが“種の重心”へ
      // 同時に引かれて一斉に向きが変わる副作用が出やすい。
      // ユーザー要望: 群れが急に全体で向きを変える挙動を消す。
      // そのため envelope 復帰力は無効化する（ローカル相互作用のみで復帰を担う）。


      // alignment は近傍速度の整列（短期）だけで決める。
        // threat が高い局面は「中心へ戻す」より「散開」を優先する。
        const float fleeCohesionScale =
          1.0f - 0.97f * glm::clamp(threatLevel, 0.0f, 1.0f);
        const glm::vec3 combinedCohesion =
          (totalCohesion + schoolCohesion) * fleeCohesionScale;
      const glm::vec3 combinedAlignment = totalAlignment;

      if (simulation.isBehaviorInspectorTarget(gIdx)) {
        simulation.recordBehaviorInteraction(
            gIdx, totalSeparation, combinedAlignment,
            totalCohesion * fleeCohesionScale,
            schoolCohesion * fleeCohesionScale, totalNeighborCount,
            schoolDistance,
            glm::length(schoolCohesion) / glm::max(selfParams.schoolCohesion, 1e-4f));
      }

      // --- 最終的な加速度をバッファに書き込み ---
      buf->accelerations[gIdx] +=
          totalSeparation + combinedAlignment + combinedCohesion;
    }
  }

  // 大型クラスタ計算後に thread_local バッファの肥大化を抑制
  if (candidates.capacity() > kCandidateCacheLimit) {
    candidates.clear();
    std::vector<std::pair<float, int>>().swap(candidates);
    candidates.reserve(kCandidateCacheLimit);
  }
  if (predatorTargetCandidates.capacity() > kPredatorCacheLimit) {
    predatorTargetCandidates.clear();
    std::vector<int>().swap(predatorTargetCandidates);
    predatorTargetCandidates.reserve(kPredatorCacheLimit);
  }
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
#undef BOIDS_DIAG_INCREMENT
#endif
}

/**
 * 分割が必要か判定する。
 *
 * 判定条件:
 * - Boid数が上限を超過
 * - 半径が閾値を超過
 * - 方向のバラつきが閾値を超過
 */
bool BoidUnit::needsSplit(float splitRadius, float directionVarThresh,
                          int maxBoids) const {
  if (static_cast<int>(indices.size()) > maxBoids)
    return true;
  if (radius > splitRadius)
    return true;

  // 方向のバラつき判定
  if (indices.size() > 1) {
    glm::vec3 avg = glm::vec3(0.00001f);
    for (int gIdx : indices) {
      // 速度ゼロの normalize を避ける（NaN混入防止）。
      avg += safeNormalizeOr(buf->velocities[gIdx], glm::vec3(0.0f, 0.0f, 1.0f));
    }
    avg /= static_cast<float>(indices.size());

    float var = 0.0f;
    for (int gIdx : indices) {
      const glm::vec3 dir =
          safeNormalizeOr(buf->velocities[gIdx], glm::vec3(0.0f, 0.0f, 1.0f));
      var += glm::length(dir - avg);
    }
    var /= static_cast<float>(indices.size());

    if (var > directionVarThresh)
      return true;
  }
  return false;
}

/**
 * 最大分散軸で指定数に分割する。
 *
 * 処理内容:
 * - 最大分散軸を特定
 * - 等間隔でグループ分け
 * - 各グループに新しいBoidUnitを作成
 */
std::vector<BoidUnit *> BoidUnit::split(int numSplits) {
  if (numSplits < 2)
    numSplits = 2;
  if (static_cast<int>(indices.size()) < numSplits)
    numSplits = static_cast<int>(indices.size());

  // 最大分散軸を求める
  int axis = 0;
  float maxVar = 0.0f;
  for (int ax = 0; ax < 3; ++ax) {
    float mean = 0.0f, var = 0.0f;
    for (int gIdx : indices)
      mean += (ax == 0   ? buf->positions[gIdx].x
               : ax == 1 ? buf->positions[gIdx].y
                         : buf->positions[gIdx].z);
    mean /= static_cast<float>(indices.size());

    for (int gIdx : indices) {
      float v = (ax == 0   ? buf->positions[gIdx].x
                 : ax == 1 ? buf->positions[gIdx].y
                           : buf->positions[gIdx].z) -
                mean;
      var += v * v;
    }
    if (var > maxVar) {
      maxVar = var;
      axis = ax;
    }
  }

  // min / max を取り等間隔で分ける
  float minVal = std::numeric_limits<float>::max();
  float maxVal = -std::numeric_limits<float>::max();
  for (int gIdx : indices) {
    float v = (axis == 0   ? buf->positions[gIdx].x
               : axis == 1 ? buf->positions[gIdx].y
                           : buf->positions[gIdx].z);
    minVal = std::min(minVal, v);
    maxVal = std::max(maxVal, v);
  }

  float interval = (maxVal - minVal) / numSplits;
  std::vector<std::vector<int>> groups(numSplits);
  for (int gIdx : indices) {
    float v = (axis == 0   ? buf->positions[gIdx].x
               : axis == 1 ? buf->positions[gIdx].y
                           : buf->positions[gIdx].z);
    int idx = std::min(numSplits - 1, int((v - minVal) / interval));
    groups[idx].push_back(gIdx);
  }

  // 子 BoidUnit を生成
  std::vector<BoidUnit *> result;
  for (const auto &g : groups) {
    if (g.empty())
      continue;
    BoidUnit *u = new BoidUnit();
    u->simulation = this->simulation;
    u->buf = buf;   // 中央バッファ共有
    u->indices = g; // インデックスだけ保持
    u->computeBoundingSphere();
    result.push_back(u);
  }
  return result;
}

/**
 * 現在のユニットを分割し子ノードとして配置する。
 *
 * 処理内容:
 * - 分割必要性を判定
 * - クラスタリングで4分割
 * - 自身は中間ノードに変更
 */
void BoidUnit::splitInPlace(int maxBoids) {
  if (!needsSplit(80.0f, 0.5f, maxBoids))
    return;

  auto splits = splitByClustering(4);

  indices.clear();
  children = std::move(splits);

  computeBoundingSphere();
}

/**
 * k-means風クラスタリングでindicesをグループ化する。
 *
 * 処理内容:
 * - 初期中心を先頭から選択
 * - 5回の反復でクラスタリング実行
 * - 各グループに新しいBoidUnitを作成
 */
std::vector<BoidUnit *> BoidUnit::splitByClustering(int numClusters) {
  if ((int)indices.size() < numClusters)
    numClusters = static_cast<int>(indices.size());
  if (numClusters < 2)
    numClusters = 2;

  // 初期中心をランダム（ここでは先頭から）に選択
  std::vector<glm::vec3> centers;
  for (int k = 0; k < numClusters; ++k)
    centers.push_back(buf->positions[indices[k]]);

  std::vector<int> assign(indices.size(), 0);

  // 反復回数は少なめに固定
  for (int iter = 0; iter < 5; ++iter) {
    // 割り当て
    for (size_t i = 0; i < indices.size(); ++i) {
      int gI = indices[i];
      float best = std::numeric_limits<float>::max();
      int bestK = 0;
      for (int k = 0; k < numClusters; ++k) {
        float d = glm::distance(buf->positions[gI], centers[k]);
        if (d < best) {
          best = d;
          bestK = k;
        }
      }
      assign[i] = bestK;
    }

    // 中心を再計算
    std::vector<glm::vec3> newCenters(numClusters, glm::vec3(0.00001f));
    std::vector<int> counts(numClusters, 0);
    for (size_t i = 0; i < indices.size(); ++i) {
      int gI = indices[i];
      newCenters[assign[i]] += buf->positions[gI];
      counts[assign[i]]++;
    }
    for (int k = 0; k < numClusters; ++k) {
      if (counts[k] > 0)
        newCenters[k] /= static_cast<float>(counts[k]);
      else
        newCenters[k] = centers[k];
    }
    centers.swap(newCenters);
  }

  // グループごとに global index をまとめる
  std::vector<std::vector<int>> groups(numClusters);
  for (size_t i = 0; i < indices.size(); ++i)
    groups[assign[i]].push_back(indices[i]);

  // 各グループから BoidUnit を生成
  std::vector<BoidUnit *> result;
  for (const auto &g : groups) {
    if (g.empty())
      continue;
    auto *u = new BoidUnit();
    u->simulation = this->simulation;
    u->buf = buf;             // 中央バッファを共有
    u->indices = g;           // インデックスだけ保持
    u->speciesId = speciesId; // 親ノードの speciesId を継承

    // buf->speciesIds に反映
    for (int gIdx : g) {
      buf->speciesIds[gIdx] = speciesId;
    }

    u->computeBoundingSphere();
    result.push_back(u);
  }
  return result;
}

/**
 * 指定されたユニットと結合可能か判定する。
 *
 * 判定条件:
 * - 中心間距離が閾値以下
 * - 平均速度差が閾値以下
 * - 結合後のBoid数が上限以下
 * - 結合後の半径が上限以下
 */
bool BoidUnit::canMergeWith(const BoidUnit &other, float mergeDist,
                            float velThresh, float maxRadius,
                            int maxBoids) const {
  // 異なる種族同士の merge は禁止する。
  // - mergeWith() は buf->speciesIds を上書きするため、種族の意味（捕食者/獲物等）が崩れる。
  if (speciesId != other.speciesId) {
    return false;
  }

  // 中心間距離
  // `distance()` を使うと sqrt が入るため、distance2 で比較する。
  if (glm::distance2(center, other.center) > (mergeDist * mergeDist))
    return false;

  // 平均速度差
  // `length()` を使うと sqrt が入るため、length2 で比較する。
  if (glm::length2(averageVelocity - other.averageVelocity) >
      (velThresh * velThresh))
    return false;

  // Boid 数上限
  if (static_cast<int>(indices.size() + other.indices.size()) > maxBoids)
    return false;

  // 結合後の中心
  glm::vec3 newCenter =
      (center * static_cast<float>(indices.size()) +
       other.center * static_cast<float>(other.indices.size())) /
      static_cast<float>(indices.size() + other.indices.size());

  // 結合後の半径
  // `distance()` の sqrt をループ内で繰り返さないように maxDist2 を集約する。
  float maxDist2 = 0.0f;
  for (int gIdx : indices) {
    maxDist2 =
        std::max(maxDist2, glm::distance2(newCenter, buf->positions[gIdx]));
  }
  for (int gIdx : other.indices) {
    maxDist2 =
        std::max(maxDist2, glm::distance2(newCenter, buf->positions[gIdx]));
  }
  const float newRadius = (maxDist2 > 0.0f) ? glm::sqrt(maxDist2) : 0.0f;
  return newRadius <= maxRadius;
}

/**
 * 他ユニットを結合する（値渡し版）。
 *
 * 処理内容:
 * - indicesを結合
 * - speciesIdを更新
 * - バウンディングスフィアを再計算
 */
void BoidUnit::mergeWith(const BoidUnit &other) {
  // indices を結合
  indices.insert(indices.end(), other.indices.begin(), other.indices.end());

  // buf->speciesIds を更新
  for (int gIdx : other.indices) {
    buf->speciesIds[gIdx] = speciesId;
  }

  computeBoundingSphere();
}

/**
 * 他ユニットを結合する（ポインタ版）。
 *
 * 処理内容:
 * - indicesを結合
 * - speciesIdを更新
 * - 自ノードを葉に変更
 * - 呼び出し側での木構造更新を前提
 */
void BoidUnit::mergeWith(BoidUnit *other) {
  // indices を結合
  indices.insert(indices.end(), other->indices.begin(), other->indices.end());

  // buf->speciesIds を更新
  for (int gIdx : other->indices) {
    buf->speciesIds[gIdx] = speciesId; // 自ノードの speciesId を適用
  }

  // 自ノードを葉に戻す
  children.clear();

  // バウンディングスフィアを再計算
  computeBoundingSphere();
}

// 兄弟ノード配下の全 Boid に反発を適用
void BoidUnit::addRepulsionToAllBoids(BoidUnit *unit,
                                      const glm::vec3 &repulsion) {
  // NOTE:
  // ここが再帰のままだと、ツリー破損や循環参照が起きた際に
  // ブラウザ側で RangeError("Maximum call stack size exceeded") として
  // 表面化する可能性がある。
  // 反復DFS＋安全弁で「落ちない」方向に寄せる（通常ケースの性能劣化はほぼ無い）。
  if (!unit) {
    return;
  }

  std::vector<std::pair<BoidUnit *, BoidUnit *>> stack;
  stack.reserve(256);
  stack.emplace_back(unit, nullptr);

  constexpr std::size_t kMaxTraversalSteps = 5'000'000;
  std::size_t steps = 0;

  while (!stack.empty()) {
    const auto [current, parent] = stack.back();
    stack.pop_back();
    if (!current) {
      continue;
    }
    if (++steps > kMaxTraversalSteps) {
      // ツリー破損などの異常ケース。無限ループ/クラッシュを避ける。
      return;
    }

    if (current->isBoidUnit()) {
      // ループ内の除算コストを避けるため、半径の逆数を先に計算しておく。
      const float invRadius = 1.0f / (current->radius + 1e-5f);
      for (int gIdx : current->indices) {
        const float d = glm::length(current->buf->positions[gIdx] - current->center);
        // 端ほど 1.0、中心 0.5
        const float w = 0.5f + 0.5f * (d * invRadius);
        current->buf->accelerations[gIdx] += repulsion * w;
      }
      continue;
    }

    for (auto it = current->children.rbegin(); it != current->children.rend(); ++it) {
      BoidUnit *child = *it;
      if (!child) {
        continue;
      }
      if (child == current || child == parent) {
        continue;
      }
      stack.emplace_back(child, current);
    }
  }
}

int BoidUnit::getMaxID() const {
  // NOTE:
  // デバッグ用途でもツリー破損時に落ちないよう、再帰ではなく反復DFSで最大IDを探索する。
  int maxID = -1; // 初期値を -1 に設定（ID が負の値になることはないと仮定）

  std::vector<std::pair<const BoidUnit *, const BoidUnit *>> stack;
  stack.reserve(256);
  stack.emplace_back(this, nullptr);

  constexpr std::size_t kMaxTraversalSteps = 5'000'000;
  std::size_t steps = 0;

  while (!stack.empty()) {
    const auto [current, parent] = stack.back();
    stack.pop_back();
    if (!current) {
      continue;
    }
    if (++steps > kMaxTraversalSteps) {
      return maxID;
    }

    for (int idx : current->indices) {
      maxID = std::max(maxID, current->buf->ids[idx]);
    }

    for (auto it = current->children.rbegin(); it != current->children.rend(); ++it) {
      const BoidUnit *child = *it;
      if (!child) {
        continue;
      }
      if (child == current || child == parent) {
        continue;
      }
      stack.emplace_back(child, current);
    }
  }

  return maxID;
}
