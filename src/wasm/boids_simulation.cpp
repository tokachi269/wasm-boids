#include <string>
#define GLM_ENABLE_EXPERIMENTAL
#include "boids_simulation.h"
#include "boids_buffers.h"
#include <chrono>
#include "platform_utils.h"
#include "pool_accessor.h"
#include "simulation_tuning.h"
#include "species_params.h"
#include <algorithm>
#include <atomic>
#include <cfloat>
#include <cmath>
#include <future>
#include <glm/glm.hpp>
#include <glm/gtx/norm.hpp>
#include <glm/gtx/rotate_vector.hpp>
#include <glm/gtx/string_cast.hpp>
#include <iostream>
#include <cstring>
#include <memory>
#include <numeric>
#include <random>
#include <type_traits>
#include <utility>
#include <vector>
#include <limits>


// 静的メンバー変数の初期化
int BoidUnit::nextId = 0;

namespace {
// NOTE: 内部チューニング（UI から直接は触れないが、挙動/性能に効く）
constexpr float kEnvelopeCenterBlend = 0.12f; // 0..1。大きいほど中心が速く追従（デバッグ用）
constexpr float kEnvelopeRadiusBlend = 0.18f; // 0..1。大きいほど半径が速く追従（デバッグ用）

constexpr int kMaxClustersPerSpecies = 32;        // 種あたりの小クラスター上限（大きいほど追跡が細かいが重い）
constexpr float kClusterHistorySeconds = 10.0f;   // 秒。EMAの時定数（大きいほど滑らかだが追従が遅い）
constexpr float kReferenceFrameSeconds = 1.0f / 60.0f;
constexpr float kClusterUpdatePeriodSeconds = 3.0f * kReferenceFrameSeconds;
constexpr float kClusterRetainSeconds = 600.0f * kReferenceFrameSeconds;
constexpr float kClusterCaptureRadiusScale = 0.4f;// cohesionRange から捕捉半径を作る係数（大きいほど吸い込みやすい）
constexpr float kClusterVelocityAlignBias = 0.35f;// 0..1目安。速度方向が近いものを優先する度合い（大きいほど方向一致重視）
constexpr int kClusterMinLeafBoids = 6;           // これ未満の leaf はノイズ候補として原則無視する
constexpr float kClusterDebugMinWeight = 18.0f;   // 可視化や school 入力に使う最小重み
constexpr float kClusterDebugMaxStaleSeconds = 45.0f * kReferenceFrameSeconds;

// dist <= linkScale * (r_i + r_j) で同一群れとする。小クラスターの半径は実際の塊の約2倍なので、
// 1に近いと離れて泳ぐ群れまでつながり、何もない中間点へ両方が引かれてしまう。
constexpr float kSchoolLinkScale = 0.7f;
constexpr int kMaxSchoolsPerSpecies = 12;         // 種あたりの大クラスター上限（大きいほど群れ分割を保持）
constexpr float kSchoolConfidenceRiseScale = 0.40f;
constexpr float kSchoolConfidenceDecayScale = 0.50f;
constexpr float kSchoolCenterMaxStepRadiusScale = 0.035f;
constexpr float kSchoolCenterMaxStepSpeedScale = 3.0f;
constexpr float kSchoolReplaceMinStaleSeconds = 20.0f * kReferenceFrameSeconds;

constexpr int kEnvelopeUpdateStride = 8;          // フレーム。エンベロープ更新間引き（大きいほど軽いが表示遅延）
constexpr int kTreeRebuildStride = 10;            // フレーム。ツリー全再構築間隔（大きいほど軽いが適応が遅い）
constexpr int kDebugRequestKeepAliveFrames = 120; // フレーム。デバッグ要求が途切れても更新を続ける（ちらつき防止）

} // namespace

namespace {
template <typename ClusterType>
bool isFreshCluster(const ClusterType &cluster, float currentTimeSeconds,
                    float maxStaleSeconds, float minWeight) {
  return cluster.active && cluster.weight >= minWeight &&
         (currentTimeSeconds - cluster.lastUpdateTimeSeconds) <= maxStaleSeconds;
}

float alphaForElapsed(float referenceAlpha, float elapsedSeconds,
                      float referenceSeconds = kClusterUpdatePeriodSeconds) {
  const float alpha = glm::clamp(referenceAlpha, 0.0f, 1.0f);
  if (!(elapsedSeconds > 0.0f) || alpha <= 0.0f) {
    return 0.0f;
  }
  if (alpha >= 1.0f) {
    return 1.0f;
  }
  return -std::expm1(std::log1p(-alpha) *
                     (elapsedSeconds / referenceSeconds));
}

float retentionForElapsed(float referenceRetention, float elapsedSeconds,
                          float referenceSeconds = kClusterUpdatePeriodSeconds) {
  const float retention = glm::clamp(referenceRetention, 0.0f, 1.0f);
  if (!(elapsedSeconds > 0.0f) || retention >= 1.0f) {
    return 1.0f;
  }
  if (retention <= 0.0f) {
    return 0.0f;
  }
  return std::exp(std::log(retention) *
                  (elapsedSeconds / referenceSeconds));
}
} // namespace

void BoidSimulation::markDebugRequest(uint8_t bits) {
  debugRequestBits_ |= bits;
  debugLastRequestFrame_ = frameCount;
}

BoidSimulation &BoidSimulation::defaultInstance() {
  static BoidSimulation instance;
  return instance;
}

BoidSimulation &BoidSimulation::instance() { return defaultInstance(); }

void BoidSimulation::setRandomSeed(uint32_t seed) {
  randomSeed_ = seed;
  randomEngine_.seed(randomSeed_);
}

void BoidSimulation::setFixedTimeStep(float dt) {
  fixedTimeStep_ = dt > 0.0f ? dt : (1.0f / 60.0f);
}

void BoidSimulation::setBehaviorInspectorIndex(int index) {
  behaviorInspectorIndex_ = index >= 0 ? index : -1;
  behaviorInspectorBuffer_.fill(0.0f);
  if (behaviorInspectorIndex_ >= 0) {
    behaviorInspectorBuffer_[1] = static_cast<float>(behaviorInspectorIndex_);
  }
}

void BoidSimulation::recordBehaviorInteraction(
    int index, const glm::vec3 &separation, const glm::vec3 &alignment,
    const glm::vec3 &cohesion, const glm::vec3 &schoolPull,
    int neighborCount, float schoolDistance, float schoolInfluenceScale) {
  if (!isBehaviorInspectorTarget(index)) {
    return;
  }
  behaviorInspectorBuffer_[0] = 1.0f;
  behaviorInspectorBuffer_[2] = separation.x;
  behaviorInspectorBuffer_[3] = separation.y;
  behaviorInspectorBuffer_[4] = separation.z;
  behaviorInspectorBuffer_[5] = alignment.x;
  behaviorInspectorBuffer_[6] = alignment.y;
  behaviorInspectorBuffer_[7] = alignment.z;
  behaviorInspectorBuffer_[8] = cohesion.x;
  behaviorInspectorBuffer_[9] = cohesion.y;
  behaviorInspectorBuffer_[10] = cohesion.z;
  behaviorInspectorBuffer_[11] = schoolPull.x;
  behaviorInspectorBuffer_[12] = schoolPull.y;
  behaviorInspectorBuffer_[13] = schoolPull.z;
  behaviorInspectorBuffer_[24] = static_cast<float>(neighborCount);
  behaviorInspectorBuffer_[25] = schoolDistance;
  behaviorInspectorBuffer_[26] = schoolInfluenceScale;
}

void BoidSimulation::recordBehaviorDesiredMotion(
    int index, const glm::vec3 &desiredDirection, float desiredSpeed) {
  if (!isBehaviorInspectorTarget(index)) {
    return;
  }
  behaviorInspectorBuffer_[0] = 1.0f;
  behaviorInspectorBuffer_[14] = desiredDirection.x;
  behaviorInspectorBuffer_[15] = desiredDirection.y;
  behaviorInspectorBuffer_[16] = desiredDirection.z;
  behaviorInspectorBuffer_[20] = desiredSpeed;
}

void BoidSimulation::recordBehaviorTurnLimited(int index) {
  if (isBehaviorInspectorTarget(index)) {
    behaviorInspectorBuffer_[22] = 1.0f;
  }
}

void BoidSimulation::recordBehaviorFinalMotion(
    int index, const glm::vec3 &actualDirection, float finalSpeed,
    bool speedClamped) {
  if (!isBehaviorInspectorTarget(index)) {
    return;
  }
  behaviorInspectorBuffer_[0] = 1.0f;
  behaviorInspectorBuffer_[17] = actualDirection.x;
  behaviorInspectorBuffer_[18] = actualDirection.y;
  behaviorInspectorBuffer_[19] = actualDirection.z;
  behaviorInspectorBuffer_[21] = finalSpeed;
  behaviorInspectorBuffer_[23] = speedClamped ? 1.0f : 0.0f;
}

uintptr_t BoidSimulation::getBehaviorInspectorPtr() {
  return behaviorInspectorIndex_ >= 0
             ? reinterpret_cast<uintptr_t>(behaviorInspectorBuffer_.data())
             : 0;
}

SpeciesParams BoidSimulation::getGlobalSpeciesParams(const std::string species) {
  const auto &globalSpeciesParams = speciesParams_;
  auto it = std::find_if(
      globalSpeciesParams.begin(), globalSpeciesParams.end(),
      [&species](const SpeciesParams &p) { return p.species == species; });
  return (it != globalSpeciesParams.end()) ? *it : SpeciesParams{};
}

void BoidSimulation::setGlobalSpeciesParams(const SpeciesParams &params) {
  auto &globalSpeciesParams = speciesParams_;
  auto it = std::find_if(globalSpeciesParams.begin(), globalSpeciesParams.end(),
                         [&params](const SpeciesParams &p) {
                           return p.species == params.species;
                         });
  if (it != globalSpeciesParams.end()) {
    *it = params; // 更新
  } else {
    globalSpeciesParams.push_back(params); // 追加
  }
  initializeBoidMemories(globalSpeciesParams);

  // 捕食者の警戒距離（影響範囲）上限を更新。
  // applyPredatorSweep が毎回 globalSpeciesParams を走査すると非常に重いので、
  // 種族パラメータ更新時にここでまとめて再計算してキャッシュする。
  maxPredatorAlertRadius_ = 1.0f;
  for (const auto &p : globalSpeciesParams) {
    if (p.isPredator) {
      continue;
    }
    maxPredatorAlertRadius_ = std::max(maxPredatorAlertRadius_,
                                      std::max(p.predatorAlertRadius, 0.0f));
  }
  speciesClusters.clear();
  speciesClusters.resize(globalSpeciesParams.size());

  speciesSchoolClusters.clear();
  speciesSchoolClusters.resize(globalSpeciesParams.size());

  // 種族構成が変わったのでデバッグ用クラスター表示も作り直し対象
  speciesClusterBufferDirty = true;
}

void BoidSimulation::updateSpeciesEnvelopes() {
  const auto &globalSpeciesParams = speciesParams_;
  const std::size_t speciesCount = globalSpeciesParams.size();
  if (speciesCount == 0) {
    speciesEnvelopes.clear();
    speciesEnvelopeBuffer.clear();
    speciesClusters.clear();
    speciesSchoolClusters.clear();
    return;
  }

  speciesEnvelopes.resize(speciesCount);
  if (speciesClusters.size() != speciesCount) {
    speciesClusters.assign(speciesCount, {});
  }
  if (speciesSchoolClusters.size() != speciesCount) {
    speciesSchoolClusters.assign(speciesCount, {});
  }
  std::vector<glm::vec3> accumCenter(speciesCount, glm::vec3(0.0f));
  std::vector<float> accumWeight(speciesCount, 0.0f);

  forEachGroup([&](const SpatialGroup &group) {
    const int sid = group.speciesId;
    if (sid < 0 || sid >= static_cast<int>(speciesCount)) {
      return;
    }
    const float w = static_cast<float>(group.count);
    accumCenter[sid] += group.center * w;
    accumWeight[sid] += w;
  });

  std::vector<glm::vec3> centers(speciesCount, glm::vec3(0.0f));
  for (std::size_t sid = 0; sid < speciesCount; ++sid) {
    if (accumWeight[sid] > 0.0f) {
      centers[sid] = accumCenter[sid] * (1.0f / accumWeight[sid]);
    } else {
      centers[sid] = speciesEnvelopes[sid].center;
    }
  }

  std::vector<float> maxRadius(speciesCount, 0.0f);
  forEachGroup([&](const SpatialGroup &group) {
    const int sid = group.speciesId;
    if (sid < 0 || sid >= static_cast<int>(speciesCount)) {
      return;
    }
    const glm::vec3 delta = group.center - centers[sid];
    const float dist = glm::length(delta);
    const float r = dist + group.radius;
    if (r > maxRadius[sid]) {
      maxRadius[sid] = r;
    }
  });

  for (std::size_t sid = 0; sid < speciesCount; ++sid) {
    BoidSimulation::SpeciesEnvelope &env = speciesEnvelopes[sid];
    const glm::vec3 targetCenter = centers[sid];
    const float targetRadius = glm::max(maxRadius[sid], 0.1f);
    const bool hasData = accumWeight[sid] > 0.0f && targetRadius > 0.0f;
    if (hasData) {
      env.center = glm::mix(env.center, targetCenter, kEnvelopeCenterBlend);
      env.radius = glm::mix(env.radius, targetRadius, kEnvelopeRadiusBlend);
      env.count = accumWeight[sid];
    } else {
      env.center = glm::mix(env.center, targetCenter, kEnvelopeCenterBlend);
      env.radius = glm::mix(env.radius, 0.0f, kEnvelopeRadiusBlend * 0.5f);
      env.count = 0.0f;
    }
  }

  const std::size_t packedCount = speciesCount * 5;
  if (speciesEnvelopeBuffer.size() != packedCount) {
    speciesEnvelopeBuffer.resize(packedCount, 0.0f);
  }
  for (std::size_t sid = 0; sid < speciesCount; ++sid) {
    const std::size_t base = sid * 5;
    const BoidSimulation::SpeciesEnvelope &env = speciesEnvelopes[sid];
    speciesEnvelopeBuffer[base] = env.center.x;
    speciesEnvelopeBuffer[base + 1] = env.center.y;
    speciesEnvelopeBuffer[base + 2] = env.center.z;
    speciesEnvelopeBuffer[base + 3] = env.radius;
    speciesEnvelopeBuffer[base + 4] = env.count;
  }
}

void BoidSimulation::updateSpeciesClusters(float dt) {
  const auto &globalSpeciesParams = speciesParams_;
  const std::size_t speciesCount = globalSpeciesParams.size();
  if (speciesCount == 0) {
    speciesClusters.clear();
    speciesClusterBufferDirty = true;
    return;
  }
  if (speciesClusters.size() != speciesCount) {
    speciesClusters.assign(speciesCount, {});
    speciesClusterBufferDirty = true;
  }

  const float safeDt = glm::clamp(dt, 1e-3f, 0.25f);
  // boid 全数ループは重いので、leaf (BoidUnit) 単位で近似集計する。
  // leaf 数はだいたい boidCount/maxBoidsPerUnit 程度なので大幅に軽くなる。
  const int boidCount = getBoidCount();
  if (boidCount <= 0) {
    for (auto &clusters : speciesClusters) {
      for (auto &cluster : clusters) {
        cluster.frameContributionCount = 0;
        cluster.frameSumPosition = glm::vec3(0.0f);
        cluster.frameSumPositionSq = glm::vec3(0.0f);
        cluster.frameSumLeafRadius = 0.0f;
        cluster.frameSumVelocity = glm::vec3(0.0f);
      }
    }
    return;
  }

  for (auto &clusters : speciesClusters) {
    for (auto &cluster : clusters) {
      cluster.frameContributionCount = 0;
      cluster.frameSumPosition = glm::vec3(0.0f);
      cluster.frameSumPositionSq = glm::vec3(0.0f);
      cluster.frameSumLeafRadius = 0.0f;
      cluster.frameSumVelocity = glm::vec3(0.0f);
    }
  }

  forEachGroup([&](const SpatialGroup &group) {
    if (group.count == 0) {
      return;
    }
    const int sid = group.speciesId;
    if (sid < 0 || sid >= static_cast<int>(speciesCount)) {
      return;
    }

    auto &clusters = speciesClusters[sid];
    const SpeciesParams &params = globalSpeciesParams[sid];

    const glm::vec3 pos = group.center;
    const glm::vec3 vel = group.averageVelocity;
    const float leafRadius = glm::max(group.radius, 0.0f);
    const int leafBoidCount = static_cast<int>(
        glm::min<std::size_t>(group.count, 1000000000u));

    if (leafBoidCount < kClusterMinLeafBoids) {
      return;
    }

    float captureRadius = glm::max(
        params.cohesionRange * kClusterCaptureRadiusScale,
        params.separationRange * 1.35f);
    // leaf 集計では中心が粗くなるため少し小さめにして誤吸い込みを抑える
    captureRadius = glm::clamp(captureRadius, 2.0f, 240.0f);
    const float expectedLeafRadius = glm::max(params.separationRange * 0.75f, 0.5f);
    const float normalizedLeafRadius = glm::max(leafRadius / expectedLeafRadius, 1.0f);
    const float compactness = static_cast<float>(leafBoidCount) /
                              (normalizedLeafRadius * normalizedLeafRadius * normalizedLeafRadius);
    if (compactness < 0.75f) {
      return;
    }

    int bestIndex = -1;
    float bestScore = captureRadius * captureRadius;
    const float velLen2 = glm::length2(vel);
    const glm::vec3 velDir = velLen2 > 1e-6f
                                 ? vel * (1.0f / glm::sqrt(velLen2))
                                 : glm::vec3(0.0f);

    for (int c = 0; c < static_cast<int>(clusters.size()); ++c) {
      const auto &cluster = clusters[c];
      if (!cluster.active) {
        continue;
      }
      const glm::vec3 diff = pos - cluster.center;
      const float distSq = glm::dot(diff, diff);
      const float matchRadius = glm::clamp(
          glm::max(params.separationRange * 1.2f, cluster.radius + leafRadius),
          2.0f, captureRadius);
      if (distSq > matchRadius * matchRadius) {
        continue;
      }
      float score = distSq;
      const float clusterVelLen2 = glm::length2(cluster.avgVelocity);
      if (clusterVelLen2 > 1e-6f && velLen2 > 1e-6f) {
        const glm::vec3 clusterVelDir =
            cluster.avgVelocity * (1.0f / glm::sqrt(clusterVelLen2));
        const float align = glm::clamp(glm::dot(clusterVelDir, velDir), -1.0f, 1.0f);
        const float alignBias = glm::mix(1.0f + kClusterVelocityAlignBias,
                                         1.0f - kClusterVelocityAlignBias,
                                         (align + 1.0f) * 0.5f);
        score *= glm::clamp(alignBias, 0.4f, 1.6f);
      }
      if (score < bestScore) {
        bestScore = score;
        bestIndex = c;
      }
    }

    if (bestIndex < 0) {
      if (clusters.size() < kMaxClustersPerSpecies) {
        SpeciesCluster cluster;
        cluster.center = pos;
        cluster.avgVelocity = vel;
        cluster.radius = glm::clamp(glm::max(params.separationRange * 2.0f, leafRadius * 1.25f),
                                    1.0f, 120.0f);
        cluster.weight = static_cast<float>(leafBoidCount);
        cluster.lastUpdateTimeSeconds = simulationTimeSeconds_;
        cluster.active = true;
        clusters.push_back(cluster);
        bestIndex = static_cast<int>(clusters.size()) - 1;
      } else if (!clusters.empty()) {
        int weakest = 0;
        float weakestScore = std::numeric_limits<float>::max();
        for (int c = 0; c < static_cast<int>(clusters.size()); ++c) {
          const float staleSeconds =
              simulationTimeSeconds_ - clusters[c].lastUpdateTimeSeconds;
          const float candidateScore = staleSeconds > kClusterDebugMaxStaleSeconds
                                           ? -staleSeconds
                                           : clusters[c].weight;
          if (candidateScore < weakestScore) {
            weakestScore = candidateScore;
            weakest = c;
          }
        }
        SpeciesCluster &cluster = clusters[weakest];
        cluster.center = pos;
        cluster.avgVelocity = vel;
        cluster.radius = glm::clamp(glm::max(params.separationRange * 2.0f, leafRadius * 1.25f),
                                    1.0f, 120.0f);
        cluster.weight = static_cast<float>(leafBoidCount);
        cluster.lastUpdateTimeSeconds = simulationTimeSeconds_;
        cluster.active = true;
        cluster.frameContributionCount = 0;
        cluster.frameSumPosition = glm::vec3(0.0f);
        cluster.frameSumPositionSq = glm::vec3(0.0f);
        cluster.frameSumLeafRadius = 0.0f;
        cluster.frameSumVelocity = glm::vec3(0.0f);
        bestIndex = weakest;
      } else {
        return;
      }
    }

    SpeciesCluster &assigned = speciesClusters[sid][bestIndex];
    const float w = static_cast<float>(leafBoidCount);
    assigned.frameSumPosition += pos * w;
    assigned.frameSumPositionSq += (pos * pos) * w;
    assigned.frameSumLeafRadius += leafRadius * w;
    assigned.frameSumVelocity += vel * w;
    assigned.frameContributionCount += leafBoidCount;
  });

  const float referenceDecayAlpha =
      1.0f - std::exp(-kClusterUpdatePeriodSeconds /
                      kClusterHistorySeconds);
  for (std::size_t sid = 0; sid < speciesCount; ++sid) {
    const SpeciesParams &params = globalSpeciesParams[sid];
    auto &clusters = speciesClusters[sid];
    for (auto &cluster : clusters) {
      if (cluster.frameContributionCount > 0) {
        const float invCount =
            1.0f / static_cast<float>(cluster.frameContributionCount);
        const glm::vec3 samplePos = cluster.frameSumPosition * invCount;
        const glm::vec3 samplePosSq = cluster.frameSumPositionSq * invCount;
        const glm::vec3 sampleVel = cluster.frameSumVelocity * invCount;
        const float meanLeafRadius =
            cluster.frameSumLeafRadius > 0.0f ? (cluster.frameSumLeafRadius * invCount) : 0.0f;

        // 分散から RMS 半径を推定して「実際の塊の大きさ」を追従させる。
        // var = E[x^2] - (E[x])^2（成分ごと） → std = sqrt(var.x+var.y+var.z)
        glm::vec3 var = samplePosSq - (samplePos * samplePos);
        var = glm::max(var, glm::vec3(0.0f));
        const float stdRadius = glm::sqrt(var.x + var.y + var.z) + meanLeafRadius;
        // だいたい 2.5σ + 近接レンジ分を、群れの見た目半径として使う
        const float radiusTarget = glm::clamp(
            stdRadius * 2.5f + glm::max(params.separationRange * 0.5f, 0.25f),
            0.75f, 240.0f);
        const float referenceHitBlend = glm::clamp(
            referenceDecayAlpha *
                static_cast<float>(cluster.frameContributionCount),
            0.04f, 0.35f);
        const float hitBlend =
            alphaForElapsed(referenceHitBlend, safeDt);
        cluster.center = glm::mix(cluster.center, samplePos, hitBlend);
        cluster.avgVelocity = glm::mix(cluster.avgVelocity, sampleVel, hitBlend);
        cluster.radius = glm::mix(
            cluster.radius, radiusTarget, alphaForElapsed(0.12f, safeDt));
        cluster.weight = glm::mix(
          cluster.weight,
          static_cast<float>(cluster.frameContributionCount),
          alphaForElapsed(0.18f, safeDt));
        cluster.lastUpdateTimeSeconds = simulationTimeSeconds_;
        cluster.active = true;
      } else {
        const float referenceRetention = glm::clamp(
            1.0f - referenceDecayAlpha * 1.3f, 0.0f, 1.0f);
        cluster.weight *=
            retentionForElapsed(referenceRetention, safeDt);
        if ((simulationTimeSeconds_ - cluster.lastUpdateTimeSeconds) >
                kClusterRetainSeconds ||
            cluster.weight < 0.25f) {
          cluster.active = false;
        }
      }
      cluster.frameContributionCount = 0;
      cluster.frameSumPosition = glm::vec3(0.0f);
      cluster.frameSumPositionSq = glm::vec3(0.0f);
      cluster.frameSumLeafRadius = 0.0f;
      cluster.frameSumVelocity = glm::vec3(0.0f);
    }

    // 実際の並進を打ち消さないよう、共有ドリフトによる中心補正は行わない。

    std::stable_sort(
        clusters.begin(), clusters.end(),
        [&](const SpeciesCluster &a, const SpeciesCluster &b) {
          if (a.active != b.active) {
            return a.active && !b.active;
          }
          if (a.lastUpdateTimeSeconds != b.lastUpdateTimeSeconds) {
            return a.lastUpdateTimeSeconds > b.lastUpdateTimeSeconds;
          }
          return a.weight > b.weight;
        });
  }

  // 中身が更新されたので、次に JS が読むタイミングで再パックする
  speciesClusterBufferDirty = true;
}

const BoidSimulation::SpeciesEnvelope *BoidSimulation::getSpeciesEnvelope(
    int speciesId) const {
  if (speciesId < 0 || speciesId >= static_cast<int>(speciesEnvelopes.size())) {
    return nullptr;
  }
  return &speciesEnvelopes[speciesId];
}

const std::vector<BoidSimulation::SpeciesCluster> *
BoidSimulation::getSpeciesClusters(int speciesId) const {
  if (speciesId < 0 || speciesId >= static_cast<int>(speciesClusters.size())) {
    return nullptr;
  }
  return &speciesClusters[speciesId];
}

uintptr_t BoidSimulation::getSpeciesEnvelopePtr() {
  markDebugRequest(kDebugRequestSpeciesEnvelopes);
  if (speciesEnvelopeBuffer.empty()) {
    return 0;
  }
  return reinterpret_cast<uintptr_t>(speciesEnvelopeBuffer.data());
}

int BoidSimulation::getSpeciesEnvelopeCount() const {
  return static_cast<int>(speciesEnvelopeBuffer.size());
}

void BoidSimulation::rebuildSpeciesClusterDebugBuffer() {
  speciesClusterBuffer.clear();

  // デバッグ用途なので、active クラスターだけをパックして送る。
  // ここはクラスター数が最大でも species*32 程度なので、毎フレームでも十分軽いが、
  // 表示OFF時の無駄を避けるため getSpeciesClustersPtr() から遅延構築する。
  if (speciesClusters.empty()) {
    return;
  }

  // ざっくりした上限で reserve（不要な再確保を減らす）
  std::size_t reserveFloats = 0;
  for (const auto &clusters : speciesClusters) {
    reserveFloats += clusters.size() * 6;
  }
  speciesClusterBuffer.reserve(reserveFloats);

  for (std::size_t sid = 0; sid < speciesClusters.size(); ++sid) {
    const auto &clusters = speciesClusters[sid];
    for (const auto &cluster : clusters) {
      if (!isFreshCluster(cluster, simulationTimeSeconds_,
                          kClusterDebugMaxStaleSeconds,
                          kClusterDebugMinWeight)) {
        continue;
      }

      speciesClusterBuffer.push_back(static_cast<float>(sid));
      speciesClusterBuffer.push_back(cluster.center.x);
      speciesClusterBuffer.push_back(cluster.center.y);
      speciesClusterBuffer.push_back(cluster.center.z);
      speciesClusterBuffer.push_back(cluster.radius);
      speciesClusterBuffer.push_back(cluster.weight);
    }
  }
}

void BoidSimulation::rebuildSpeciesSchoolClusterDebugBuffer() {
  speciesSchoolClusterBuffer.clear();

  // デバッグ用途なので active の群れ（大クラスター）だけをパックして送る。
  // 群れ数は小さい（species*12 程度）ため、構築コストは軽いが、
  // 表示OFF時の無駄を避けるため getSpeciesSchoolClustersPtr() から遅延構築する。
  if (speciesSchoolClusters.empty()) {
    return;
  }

  // ざっくりした上限で reserve（不要な再確保を減らす）
  std::size_t reserveFloats = 0;
  for (const auto &schools : speciesSchoolClusters) {
    reserveFloats += schools.size() * 6;
  }
  speciesSchoolClusterBuffer.reserve(reserveFloats);

  for (std::size_t sid = 0; sid < speciesSchoolClusters.size(); ++sid) {
    const auto &schools = speciesSchoolClusters[sid];
    for (const auto &school : schools) {
      if (!isFreshCluster(school, simulationTimeSeconds_,
                          kClusterDebugMaxStaleSeconds,
                          kClusterDebugMinWeight)) {
        continue;
      }

      speciesSchoolClusterBuffer.push_back(static_cast<float>(sid));
      speciesSchoolClusterBuffer.push_back(school.center.x);
      speciesSchoolClusterBuffer.push_back(school.center.y);
      speciesSchoolClusterBuffer.push_back(school.center.z);
      speciesSchoolClusterBuffer.push_back(school.radius);
      speciesSchoolClusterBuffer.push_back(school.weight);
    }
  }
}

uintptr_t BoidSimulation::getSpeciesClustersPtr() {
  markDebugRequest(kDebugRequestSpeciesClusters);
  if (speciesClusterBufferDirty) {
    rebuildSpeciesClusterDebugBuffer();
    speciesClusterBufferDirty = false;
  }
  if (speciesClusterBuffer.empty()) {
    return 0;
  }
  return reinterpret_cast<uintptr_t>(speciesClusterBuffer.data());
}

int BoidSimulation::getSpeciesClustersCount() const {
  return static_cast<int>(speciesClusterBuffer.size());
}

uintptr_t BoidSimulation::getSpeciesSchoolClustersPtr() {
  // 大クラスターは小クラスターを前提にするため、両方を要求扱いにする。
  markDebugRequest(kDebugRequestSpeciesClusters | kDebugRequestSpeciesSchoolClusters);
  if (speciesSchoolClusterBufferDirty) {
    rebuildSpeciesSchoolClusterDebugBuffer();
    speciesSchoolClusterBufferDirty = false;
  }
  if (speciesSchoolClusterBuffer.empty()) {
    return 0;
  }
  return reinterpret_cast<uintptr_t>(speciesSchoolClusterBuffer.data());
}

int BoidSimulation::getSpeciesSchoolClustersCount() const {
  return static_cast<int>(speciesSchoolClusterBuffer.size());
}

BoidSimulation::BoidSimulation()
    : root(nullptr), frameCount(0), splitIndex(0), mergeIndex(0),
  // 以前は JS 側から buildSpatialIndex(16) として明示指定していた。
  // build を引数なしに統一したため、デフォルトを 16 に揃えて挙動/性能を保つ。
  maxBoidsPerUnit(16), randomEngine_(randomSeed_) {}

BoidSimulation::~BoidSimulation() {
  if (root) {
    returnNodeToPool(root);
    root = nullptr;
  }
  treeSpatialIndex_.setRoot(nullptr);
  clearPool();
}

// プール管理
BoidUnit *BoidSimulation::getUnitFromPool() {
  BoidUnit *unit = nullptr;
  {
    std::lock_guard lock(unitPoolMutex_); // 枝を手分けして組み立てる間に同時に呼ばれる
    if (unitPool.empty()) {
      unit = new BoidUnit();
    } else {
      unit = unitPool.top();
      unitPool.pop();
    }
  }
  unit->children.clear();
  unit->indices.clear();
  unit->center = glm::vec3(0.0f);
  unit->averageVelocity = glm::vec3(0.0f);
  unit->radius = 0.0f;
  unit->simpleDensity = 0.0f;
  unit->frameCount = 0;
  unit->speciesId = -1;
  unit->simulation = this;
  unit->buf = &buf;
  return unit;
}

void BoidSimulation::returnUnitToPool(BoidUnit *unit) {
  if (!unit)
    return;

  // NOTE:
  // ここが再帰のままだと、ツリー破損（循環参照）や想定外の深さで
  // ブラウザ側で RangeError("Maximum call stack size exceeded") が発生し得る。
  // 反復DFS＋安全弁で、クラッシュを避ける。
  // NOTE: ここは頻繁に呼ばれる可能性があるので、thread_local でスタックを再利用し、
  // allocator負荷（vectorの確保/破棄）を抑える。
  static thread_local std::vector<std::pair<BoidUnit *, BoidUnit *>> stack;
  stack.clear();
  if (stack.capacity() < 256) {
    stack.reserve(256);
  }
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
      return;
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
    current->children.clear();
    unitPool.push(current);
  }
}

void BoidSimulation::returnNodeToPool(BoidUnit *node) {
  // returnUnitToPool と同等だが、過去互換のため残している。
  returnUnitToPool(node);
}

void BoidSimulation::clearPool() {
  while (!unitPool.empty()) {
    delete unitPool.top();
    unitPool.pop();
  }
}

void BoidSimulation::forEachGroup(const GroupVisitor &visitor) const {
  if (!activeSpatialIndex_ || !visitor) {
    return;
  }
  activeSpatialIndex_->forEachGroup(visitor);
}

void BoidSimulation::forEachCandidateIntersectingSphere(
    const glm::vec3 &center, float radius,
    const CandidateVisitor &visitor) const {
  if (!activeSpatialIndex_ || !visitor) {
    return;
  }
  activeSpatialIndex_->forEachCandidateIntersectingSphere(center, radius,
                                                           visitor);
}

// ダブルバッファのRead側をレンダリング用ポインタに設定
void BoidSimulation::setRenderPointersToReadBuffers() {
  renderPositionsPtr_ = buf.positions.empty()
                            ? 0
                            : reinterpret_cast<uintptr_t>(
                                  buf.positions.data());
  renderVelocitiesPtr_ = buf.velocities.empty()
                             ? 0
                             : reinterpret_cast<uintptr_t>(
                                   buf.velocities.data());
  renderOrientationsPtr_ = buf.orientations.empty()
                               ? 0
                               : reinterpret_cast<uintptr_t>(
                                     buf.orientations.data());
}

// ダブルバッファのWrite側をレンダリング用ポインタに設定
void BoidSimulation::setRenderPointersToWriteBuffers() {
  renderPositionsPtr_ = buf.positionsWrite.empty()
                            ? 0
                            : reinterpret_cast<uintptr_t>(
                                  buf.positionsWrite.data());
  renderVelocitiesPtr_ = buf.velocitiesWrite.empty()
                             ? 0
                             : reinterpret_cast<uintptr_t>(
                                   buf.velocitiesWrite.data());
  renderOrientationsPtr_ = buf.orientationsWrite.empty()
                               ? 0
                               : reinterpret_cast<uintptr_t>(
                                     buf.orientationsWrite.data());
}

void BoidSimulation::build() {
  // 既存の root を削除して再生成
  if (root) {
    returnNodeToPool(root);
  }
  root = getUnitFromPool();
  root->simulation = this;
  root->buf = &buf; // 中央バッファを共有
  treeSpatialIndex_.setRoot(root);

  // すべての Boid インデックスを作成
  std::vector<int> indices(buf.positions.size());
  std::iota(indices.begin(), indices.end(), 0);

  // 大きいまとまりは順に分け、小さくなった枝から手分けして組み立てる。
  std::vector<int> scratch;
  const std::size_t taskLimit = simulationTaskLimit();
  if (taskLimit <= 1 || isUnitSimpleDensityRequested()) {
    buildRecursive(root, indices, scratch, nullptr);
  } else {
    DeferredBranches deferred;
    deferred.branchSize = indices.size() / (taskLimit * 3);
    buildRecursive(root, indices, scratch, &deferred);
    std::atomic<std::size_t> next{0};
    const auto buildBranches = [&] {
      std::vector<int> branchScratch;
      for (std::size_t i = next++; i < deferred.branches.size(); i = next++) {
        const auto &[node, branch] = deferred.branches[i];
        buildRecursive(node, branch, branchScratch, nullptr);
      }
    };
    std::vector<std::future<void>> helpers;
    for (std::size_t i = 1; i < taskLimit; ++i) {
      helpers.push_back(getThreadPool().enqueue(buildBranches));
    }
    buildBranches();
    for (auto &helper : helpers) helper.get();
    // 境界は子から親の順に求める。
    for (auto it = deferred.trunk.rbegin(); it != deferred.trunk.rend(); ++it) {
      (*it)->computeBoundingSphere();
    }
  }
  setRenderPointersToReadBuffers();
}

// indices は子へ渡す順に並べ替えられる。scratch は再帰全体で使い回す。
// deferred を渡すと、小さくなった枝は組み立てずにそこへ残す。
void BoidSimulation::buildRecursive(BoidUnit *node, std::span<int> indices,
                                    std::vector<int> &scratch,
                                    DeferredBranches *deferred) {
  if (deferred && indices.size() <= deferred->branchSize) {
    deferred->branches.emplace_back(node, indices);
    return;
  }

  // 既存の children をクリア
  node->children.clear();

  // 個体が存在しない場合は安全に早期リターン（メモリアクセス違反を防止）
  if (indices.empty()) {
    node->indices.clear();
    node->speciesId = -1;
    node->center = glm::vec3(0.0f);
    node->averageVelocity = glm::vec3(0.0f);
    node->radius = 0.0f;
    return;
  }

  // 末端ノード（葉）の処理
  if ((int)indices.size() <= maxBoidsPerUnit) {
    node->indices.assign(indices.begin(), indices.end());

    // 種が 1 種類かどうかを判定
    int firstSpeciesId = buf.speciesIds[indices[0]];
    bool mixedSpecies = false;
    for (int i : indices) {
      if (buf.speciesIds[i] != firstSpeciesId) {
        mixedSpecies = true;
        break;
      }
    }

    if (!mixedSpecies) {
      // 種が 1 種類の場合
      node->speciesId = firstSpeciesId;
    } else {
      // 種が混在している場合、種ごとに再分割（線形バケット化）
      // 最大種数を想定して固定サイズ配列を使用（O(N)処理）
      const int MAX_SPECIES = 16;
      std::vector<int> speciesBuckets[MAX_SPECIES];
      std::vector<int> usedSpecies;

      // 線形スキャンで種別バケット化
      for (int i : indices) {
        int speciesId = buf.speciesIds[i];
        if (speciesId >= 0 && speciesId < MAX_SPECIES) {
          if (speciesBuckets[speciesId].empty()) {
            usedSpecies.push_back(speciesId);
          }
          speciesBuckets[speciesId].push_back(i);
        }
      }

      // 使用された種別のみ処理
      for (int speciesId : usedSpecies) {
        const std::vector<int> &groupIndices = speciesBuckets[speciesId];

        auto *child = getUnitFromPool();
        child->buf = node->buf;
        child->indices = groupIndices;
        child->speciesId = speciesId;

        for (int gIdx : groupIndices) {
          buf.speciesIds[gIdx] = speciesId;
        }

        child->computeBoundingSphere();
        node->children.push_back(child);
      }
    }

    node->computeBoundingSphere();
    return;
  }

  // 空間的に分割
  float mean[3] = {0}, var[3] = {0};
  for (int i : indices) {
    const glm::vec3 &p = buf.positions[i];
    mean[0] += p.x;
    mean[1] += p.y;
    mean[2] += p.z;
  }
  for (int k = 0; k < 3; ++k)
    mean[k] /= indices.size();

  float minVal[3] = {FLT_MAX, FLT_MAX, FLT_MAX};
  float maxVal[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
  for (int i : indices) {
    const glm::vec3 &p = buf.positions[i];
    for (int k = 0; k < 3; ++k) {
      var[k] += (p[k] - mean[k]) * (p[k] - mean[k]);
      minVal[k] = std::min(minVal[k], p[k]);
      maxVal[k] = std::max(maxVal[k], p[k]);
    }
  }
  int axis = (var[1] > var[0]) ? 1 : 0;
  if (var[2] > var[axis])
    axis = 2;

  // 中点で分割
  const float midVal = (minVal[axis] + maxVal[axis]) * 0.5f;
  const auto isLeft = [&](int i) { return buf.positions[i][axis] < midVal; };
  std::size_t leftCount = std::count_if(indices.begin(), indices.end(), isLeft);
  const std::size_t rightCount = indices.size() - leftCount;

  // 極端な偏りの場合のフォールバック（50/50に近い分割を強制）
  if (leftCount == 0 || rightCount == 0 || leftCount > indices.size() * 0.8f ||
      rightCount > indices.size() * 0.8f) {
    // nth_elementで中央値分割
    leftCount = indices.size() / 2;
    std::nth_element(indices.begin(), indices.begin() + leftCount,
                     indices.end(), [&](int a, int b) {
                       return buf.positions[a][axis] < buf.positions[b][axis];
                     });
  } else {
    // 左右それぞれの元の並びを保つ。
    scratch.clear();
    auto nextLeft = indices.begin();
    for (int i : indices) {
      if (isLeft(i)) {
        *nextLeft++ = i;
      } else {
        scratch.push_back(i);
      }
    }
    std::copy(scratch.begin(), scratch.end(), nextLeft);
  }

  auto *leftChild = getUnitFromPool();
  auto *rightChild = getUnitFromPool();
  leftChild->buf = node->buf;
  rightChild->buf = node->buf;
  leftChild->simulation = this;
  rightChild->simulation = this;

  node->children.push_back(leftChild);
  node->children.push_back(rightChild);

  node->speciesId = -1; // 内部ノードは種を持たない
  if (deferred) deferred->trunk.push_back(node);
  buildRecursive(leftChild, indices.first(leftCount), scratch, deferred);
  buildRecursive(rightChild, indices.subspan(leftCount), scratch, deferred);
  if (!deferred) node->computeBoundingSphere();
}

void BoidSimulation::update(float dt) {
  using PhaseClock = std::chrono::steady_clock;
  const auto recordPhase = [this](Phase phase, PhaseClock::time_point start,
                                  long calls) {
    recordPhaseTiming(
        phase,
        std::chrono::duration<double, std::milli>(PhaseClock::now() - start)
            .count(),
        calls);
  };
  // NOTE:
  // dt が NaN/Inf/負だと、全個体が同じ汚染を共有して「全体ガガガ/全体停止」になりやすい。
  // ここは1フレーム1回の防波堤としてコスト無視できる。
  if (!std::isfinite(dt) || dt < 0.0f) {
    dt = 0.0f;
  }
  const float safeDt = glm::clamp(dt, 0.0f, 0.1f);
  simulationTimeSeconds_ += safeDt;
  const float simulationStepDt = safeDt * 5.0f;
  const int interactionSlices =
      std::clamp(gSimulationTuning.interactionStepFrames, 1, 4);
  const int interactionSlice = interactionFrameCounter_ % interactionSlices;
  if (safeDt > 0.0f) ++interactionFrameCounter_;

  if (behaviorInspectorIndex_ >= 0) {
    behaviorInspectorBuffer_.fill(0.0f);
    behaviorInspectorBuffer_[1] = static_cast<float>(behaviorInspectorIndex_);
  }

  const bool debugRecent = (frameCount - debugLastRequestFrame_) <= kDebugRequestKeepAliveFrames;
  if (!debugRecent) {
    debugRequestBits_ = 0;
  }

  const bool wantsEnvelopes = debugRecent && (debugRequestBits_ & kDebugRequestSpeciesEnvelopes) != 0;

  if (wantsEnvelopes && (frameCount % kEnvelopeUpdateStride) == 0) {
    updateSpeciesEnvelopes();
  }

  spreadStartle();

  // 木構造全体を再帰的に更新
  const auto updateRecursiveStart = PhaseClock::now();
  if (root) {
    try {
      setRenderPointersToReadBuffers();
      root->updateRecursive(simulationStepDt, interactionSlice,
                            interactionSlices);
      if (safeDt > 0.0f) {
        setRenderPointersToWriteBuffers();
        buf.swapReadWrite();
        setRenderPointersToReadBuffers();
      }
    } catch (const std::exception &e) {
      std::cerr << "Exception caught: " << e.what() << std::endl;
    } catch (...) {
      std::cerr << "Unknown exception caught" << std::endl;
    }
  } else {
    setRenderPointersToReadBuffers();
  }
  if (safeDt > 0.0f && interactionSlice == 0) {
    ++interactionUpdateCount_;
  }
  recordPhase(Phase::UpdateRecursive, updateRecursiveStart, root ? 1 : 0);

  // NOTE:
  // speciesClusters / speciesSchoolClusters は「デバッグ描画」だけでなく、
  // シミュレーション本体（例: 大クラスタ引力）でも参照される。
  // そのため計算自体は常時行い、JSへ渡すフラット配列の再パックだけを要求駆動にする。
  // 計算頻度は負荷に追従する従来の3 frame周期とし、追従量には
  // その間に実際に経過した simulation time を使う。
  const auto clusterUpdateStart = PhaseClock::now();
  constexpr int kClusterUpdateStride = 3;
  clusterUpdateDtAccumulator_ += safeDt;
  const bool shouldUpdateClusters = (frameCount % kClusterUpdateStride) == 0;
  if (shouldUpdateClusters) {
    const float clusteredDt = clusterUpdateDtAccumulator_;
    clusterUpdateDtAccumulator_ = 0.0f;

    updateSpeciesClusters(clusteredDt);
    // 小クラスターを素材に、より大きい「群れ」中心を推定（10秒EMAで安定化）。
    updateSpeciesSchoolClusters(clusteredDt);
  }
  recordPhase(Phase::ClusterUpdate, clusterUpdateStart,
              shouldUpdateClusters ? 1 : 0);
  frameCount++;

  // 15 frameごとに葉ノードを再収集する。
  // ツリーの split/merge は leafCache を前提にするため、定期的に収集し直す。
  constexpr int kLeafCacheRecollectStride = 15; // フレーム。大きいほど軽いが反応が遅い
  if (frameCount % kLeafCacheRecollectStride == 0) {
    leafCache.clear();
    if (root) {
      collectLeavesForCache(root, nullptr);
    }
    splitIndex = 0;
    mergeIndex = 0;
  }

  // 10 frameごとに木構造を再構築する。
  const auto buildStart = PhaseClock::now();
  const bool shouldRebuildTree =
      (frameCount % kTreeRebuildStride) == 0;
  if (shouldRebuildTree) {
    build();
    // printTree(root, 0); // ツリー構造をログに出力

    // NOTE:
    // build() は root 以下のノードをプールに返却して再利用する。
    // そのため、再構築前に集めた leafCache の node/parent ポインタは全て無効になる。
    // これをクリアしないと、後段の split/merge が「返却済みノード」を触って
    // メモリ破壊 → 全体ガガガ/停止 になり得る。
    leafCache.clear();
    splitIndex = 0;
    mergeIndex = 0;
  }
  recordPhase(Phase::Build, buildStart,
              shouldRebuildTree ? 1 : 0);

  const auto reorderStart = PhaseClock::now();
  const bool shouldReorder =
      spatialReorderCadence_ > 0 &&
      shouldRebuildTree &&
      (frameCount % spatialReorderCadence_) == 0;
  const bool reordered = shouldReorder && reorderStorageByLeafOrder();
  recordPhase(Phase::Reorder, reorderStart, reordered ? 1 : 0);

  // 分割と結合の処理
  const auto splitMergeStart = PhaseClock::now();
  if (!leafCache.empty()) {
    constexpr int kSplitMergeWorkBudget = 12;
    // 分割
    for (int i = 0; i < kSplitMergeWorkBudget && splitIndex < (int)leafCache.size();
         ++i, ++splitIndex) {
      BoidUnit *u = leafCache[splitIndex].node;
      // needsSplit(splitRadius, directionVarThresh, maxBoidsPerUnit)
      // - splitRadius: 大きいほど分割しにくい（半径条件）
      // - directionVarThresh: 大きいほど分割しにくい（方向ばらつき条件）
      // - maxBoidsPerUnit: 大きいほど分割しにくい（個体数条件）
      if (u && u->needsSplit(40.0f, 0.5f, maxBoidsPerUnit)) {
        u->splitInPlace(maxBoidsPerUnit);
        leafCache.clear();
        break;
      }
    }

    // 結合
    for (int i = 0; i < kSplitMergeWorkBudget && mergeIndex < (int)leafCache.size();
         ++i, ++mergeIndex) {
      for (int j = mergeIndex + 1; j < (int)leafCache.size(); ++j) {
        BoidUnit *a = leafCache[mergeIndex].node;
        BoidUnit *b = leafCache[j].node;
        BoidUnit *parent = leafCache[j].parent;
        if (a && b && parent && a->canMergeWith(*b)) {
          leafCache.clear();
          a->mergeWith(b);
          // 親子リンクを遡らずに葉ノードを除去し、プールに戻す
          auto it =
              std::find(parent->children.begin(), parent->children.end(), b);
            if (it != parent->children.end()) {
              parent->children.erase(it);
            }
            returnNodeToPool(b);
          break;
        }
      }
    }
  }
  recordPhase(Phase::SplitMerge, splitMergeStart, 1);

}

// 捕食者がいなくても、ときどき1匹が驚く。隣の反転を見た魚が次々に反応し、
// 驚きは泳ぐ速さよりずっと速く広がるので、周囲の一帯がほぼ同時に向きを変える。
void BoidSimulation::spreadStartle() {
  const float interval = gSimulationTuning.startleInterval;
  if (!(interval > 0.0f) || gSimulationTuning.maxEscapeWeight <= 0.0f ||
      buf.positions.empty()) {
    startle_.reach = 0.0f;
    return;
  }
  if (simulationTimeSeconds_ >= nextStartleSeconds_) {
    std::uniform_real_distribution<float> unit(-1.0f, 1.0f);
    nextStartleSeconds_ = simulationTimeSeconds_ +
                          interval * (1.0f + 0.6f * unit(startleRandom_));
    std::uniform_int_distribution<std::size_t> pick(0, buf.positions.size() - 1);
    const std::size_t index = pick(startleRandom_);
    startle_.reach = 0.0f;
    if (!speciesParams_[buf.speciesIds[index]].isPredator) {
      const glm::vec3 direction(unit(startleRandom_), 0.4f * unit(startleRandom_),
                                unit(startleRandom_));
      startle_.speciesId = buf.speciesIds[index];
      startle_.origin = buf.positions[index];
      startle_.reach = 2.5f + 1.0f * unit(startleRandom_);
      startle_.front = 0.0f;
      // 最初の1匹が避けた相手のいる側。周囲の魚もそこから離れる。
      startle_.threat = startle_.origin -
          direction * (startle_.reach / glm::max(glm::length(direction), 1e-3f));
    }
  }
  if (startle_.front >= startle_.reach) return;
  constexpr float kWaveStep = 0.3f; // 1フレームに進む距離
  const float next = startle_.front + kWaveStep;
  for (std::size_t i = 0; i < buf.positions.size(); ++i) {
    if (buf.speciesIds[i] != startle_.speciesId) continue;
    const float distance = glm::distance(buf.positions[i], startle_.origin);
    if (distance < startle_.front || distance >= next) continue;
    const float strength =
        1.0f - glm::smoothstep(0.4f * startle_.reach, startle_.reach, distance);
    buf.predatorThreats[i] = glm::max(buf.predatorThreats[i], strength);
    buf.predatorInfluences[i] +=
        glm::normalize(buf.positions[i] - startle_.threat + glm::vec3(1e-5f)) * strength;
  }
  startle_.front = next;
}

void BoidSimulation::resetPhaseTimings() {
  phaseTimings_ = {};
  parallelTimings_ = {};
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
  std::lock_guard<std::mutex> lock(interactionDiagnosticsMutex_);
  interactionDiagnostics_ = {};
#endif
}

#ifdef BOIDS_INTERACTION_DIAGNOSTICS
InteractionDiagnostics BoidSimulation::getInteractionDiagnostics() const {
  std::lock_guard<std::mutex> lock(interactionDiagnosticsMutex_);
  return interactionDiagnostics_;
}

void BoidSimulation::mergeInteractionDiagnostics(
    const InteractionDiagnostics &diagnostics) {
  std::lock_guard<std::mutex> lock(interactionDiagnosticsMutex_);
  interactionDiagnostics_.merge(diagnostics);
}
#endif

void BoidSimulation::recordPhaseTiming(Phase phase, double milliseconds,
                                       long calls) {
  const int index = static_cast<int>(phase);
  if (index < 0 || index >= kPhaseCount) {
    return;
  }
  phaseTimings_.ms[index] += milliseconds;
  phaseTimings_.calls[index] += calls;
}

void BoidSimulation::recordParallelTimings(int phase,
                                           const double *milliseconds,
                                           std::size_t count) {
  if (phase < 0 || phase >= kParallelPhaseCount || !milliseconds || count == 0) {
    return;
  }
  double sum = 0.0;
  double maximum = 0.0;
  double minimum = milliseconds[0];
  for (std::size_t i = 0; i < count; ++i) {
    sum += milliseconds[i];
    maximum = std::max(maximum, milliseconds[i]);
    minimum = std::min(minimum, milliseconds[i]);
  }
  auto &timings = parallelTimings_;
  timings.taskMs[phase] += sum;
  timings.maxTaskMs[phase] = std::max(timings.maxTaskMs[phase], maximum);
  if (timings.tasks[phase] == 0) {
    timings.minTaskMs[phase] = minimum;
  } else {
    timings.minTaskMs[phase] = std::min(timings.minTaskMs[phase], minimum);
  }
  timings.tasks[phase] += static_cast<long>(count);
  ++timings.frames[phase];
  const double mean = sum / static_cast<double>(count);
  if (mean > 0.0) {
    timings.worstMaxOverMean[phase] =
        std::max(timings.worstMaxOverMean[phase], maximum / mean);
  }
}

void BoidSimulation::beginLocalitySample() {
  localitySamplingEnabled_.store(false, std::memory_order_relaxed);
  for (int kind = 0; kind < kLocalityKindCount; ++kind) {
    localityDistanceSum_[kind].store(0, std::memory_order_relaxed);
    localitySamples_[kind].store(0, std::memory_order_relaxed);
    for (int bucket = 0; bucket < 6; ++bucket) {
      localityBuckets_[kind][bucket].store(0, std::memory_order_relaxed);
    }
  }
  localitySamplingEnabled_.store(true, std::memory_order_relaxed);
}

BoidSimulation::LocalityStats BoidSimulation::getLocalityStats() const {
  LocalityStats result{};
  for (int kind = 0; kind < kLocalityKindCount; ++kind) {
    result.distanceSum[kind] =
        localityDistanceSum_[kind].load(std::memory_order_relaxed);
    result.samples[kind] =
        localitySamples_[kind].load(std::memory_order_relaxed);
    for (int bucket = 0; bucket < 6; ++bucket) {
      result.buckets[kind][bucket] =
          localityBuckets_[kind][bucket].load(std::memory_order_relaxed);
    }
  }
  return result;
}

void BoidSimulation::recordNeighborIndexDistance(int kind, int selfIndex,
                                                 int neighborIndex) {
  if (!localitySamplingEnabled_.load(std::memory_order_relaxed)) {
    return;
  }
  if (kind < 0 || kind >= kLocalityKindCount) {
    return;
  }
  const uint64_t distance = static_cast<uint64_t>(
      selfIndex >= neighborIndex ? selfIndex - neighborIndex
                                 : neighborIndex - selfIndex);
  int bucket = 5;
  if (distance <= 1) {
    bucket = 0;
  } else if (distance <= 4) {
    bucket = 1;
  } else if (distance <= 16) {
    bucket = 2;
  } else if (distance <= 64) {
    bucket = 3;
  } else if (distance <= 256) {
    bucket = 4;
  }
  localityBuckets_[kind][bucket].fetch_add(1, std::memory_order_relaxed);
  localityDistanceSum_[kind].fetch_add(distance, std::memory_order_relaxed);
  localitySamples_[kind].fetch_add(1, std::memory_order_relaxed);
}

void BoidSimulation::updateFixedStep(float simulationDt, float realDt) {
  const float stepDt = simulationDt > 0.0f ? simulationDt : fixedTimeStep_;
  if (!(stepDt > 0.0f)) {
    return;
  }

  const float clampedRealDt =
      (std::isfinite(realDt) && realDt > 0.0f) ? glm::min(realDt, 0.25f) : 0.0f;
  simulationDtAccumulator_ += clampedRealDt;

  constexpr int kMaxSubsteps = 8;
  int substeps = 0;
  while (simulationDtAccumulator_ >= stepDt && substeps < kMaxSubsteps) {
    update(stepDt);
    simulationDtAccumulator_ -= stepDt;
    ++substeps;
  }

  if (substeps == kMaxSubsteps && simulationDtAccumulator_ > stepDt) {
    simulationDtAccumulator_ = glm::min(simulationDtAccumulator_, stepDt);
  }
}

// 分割判定を局所的に適用
void BoidSimulation::trySplitRecursive(BoidUnit *node) {
  if (!node)
    return;
  if (node->isBoidUnit() && node->needsSplit(40.0f, 0.5f, maxBoidsPerUnit)) {
    node->splitInPlace(maxBoidsPerUnit);
  }
  for (auto *c : node->children)
    trySplitRecursive(c);
}
void BoidSimulation::initializeBoids(
    const std::vector<SpeciesParams> &speciesParamsList, float posRange,
    float velRange) {
  frameCount = 0;
  simulationTimeSeconds_ = 0.0f;
  startleRandom_.seed(randomSeed_ + 1u);
  nextStartleSeconds_ = 0.0f;
  clusterUpdateDtAccumulator_ = 0.0f;
  interactionFrameCounter_ = 0;
  interactionUpdateCount_ = 0;
  simulationDtAccumulator_ = 0.0f;
  auto &globalSpeciesParams = speciesParams_;
  // globalSpeciesParams を更新
  try {
    globalSpeciesParams = speciesParamsList; // コピー操作
  } catch (const std::length_error &e) {
    std::cerr << "Error updating globalSpeciesParams: " << e.what()
              << std::endl;
    return;
  }

  // 全体の個体数を計算
  int totalCount = 0;
  for (const auto &species : globalSpeciesParams) {
    totalCount += species.count;
  }

  // バッファを確保（読み／書きの両方をゼロ初期化）
  buf.reserveAll(totalCount);
  buf.resizeAll(totalCount);
  std::fill(buf.accelerations.begin(), buf.accelerations.end(), glm::vec3(0.0f));
  std::fill(buf.predatorInfluences.begin(), buf.predatorInfluences.end(), glm::vec3(0.0f));
  std::fill(buf.obstacleAvoidanceTangents.begin(),
            buf.obstacleAvoidanceTangents.end(), glm::vec3(0.0f));
  std::fill(buf.obstacleAvoidanceIds.begin(), buf.obstacleAvoidanceIds.end(),
            -1);
  std::fill(buf.stresses.begin(), buf.stresses.end(), 0.0f);
  std::fill(buf.predatorThreats.begin(), buf.predatorThreats.end(), 0.0f);
  std::fill(buf.predatorTargetIndices.begin(), buf.predatorTargetIndices.end(), -1);
  std::fill(buf.predatorTargetTimers.begin(), buf.predatorTargetTimers.end(), 0.0f);
  std::fill(buf.predatorRestTimers.begin(), buf.predatorRestTimers.end(), 0.0f);
  std::fill(buf.predatorChaseTimers.begin(), buf.predatorChaseTimers.end(), 0.0f);
  std::fill(buf.predatorApproachDirs.begin(), buf.predatorApproachDirs.end(), glm::vec3(0.0f));
  std::fill(buf.predatorDisengageDirs.begin(), buf.predatorDisengageDirs.end(), glm::vec3(0.0f));
  std::fill(buf.velocitiesWrite.begin(), buf.velocitiesWrite.end(), glm::vec3(0.0f));
  std::fill(buf.positionsWrite.begin(), buf.positionsWrite.end(), glm::vec3(0.0f));
  std::fill(buf.orientationsWrite.begin(), buf.orientationsWrite.end(), glm::quat(1.0f, 0.0f, 0.0f, 0.0f));

  // 各種族の個体を生成
  int offset = 0;
  randomEngine_.seed(randomSeed_);
  std::uniform_real_distribution<float> posDist(-posRange, posRange);
  std::uniform_real_distribution<float> velDist(-velRange, velRange);

  for (size_t speciesId = 0; speciesId < globalSpeciesParams.size();
       ++speciesId) {
    const auto &species = globalSpeciesParams[speciesId];

    // 初期化時に乱数で速度を与えると、有限個サンプルの偏りで
    // 種ごとの平均速度（重心ドリフト）が残ることがある。
    // alignment と minSpeed の組み合わせでその偏りが増幅されると、
    // 「全員が同じ方向に向かって遠くへ行く」挙動になりやすい。
    // ここでは種ごとに平均速度を引いて、並進だけを打ち消しておく。
    glm::vec3 speciesVelocitySum(0.0f);
    const int speciesBegin = offset;

    for (int i = 0; i < species.count; ++i) {
      buf.positions[offset] =
        glm::vec3(posDist(randomEngine_), posDist(randomEngine_), posDist(randomEngine_));
      const glm::vec3 v =
        glm::vec3(velDist(randomEngine_), velDist(randomEngine_), velDist(randomEngine_));
      buf.velocities[offset] = v;
      speciesVelocitySum += v;
      buf.ids[offset] = offset;
      buf.speciesIds[offset] = speciesId;
      ++offset;
    }

    const int speciesCount = species.count;
    if (speciesCount > 0) {
      const glm::vec3 meanVelocity = speciesVelocitySum / float(speciesCount);
      for (int i = 0; i < speciesCount; ++i) {
        // 向きは乱数のまま、速さだけ最初から巡航速度にする。
        glm::vec3 &velocity = buf.velocities[speciesBegin + i];
        velocity -= meanVelocity;
        velocity *= species.maxSpeed / glm::max(glm::length(velocity), 1e-6f);
      }
    }
  }

  buf.syncWriteFromRead();
  setRenderPointersToReadBuffers();

  // 木構造を再構築
  if (root) {
    returnNodeToPool(root);
  }
  root = getUnitFromPool();
  root->simulation = this;
  root->buf = &buf;
  treeSpatialIndex_.setRoot(root);

  std::vector<int> indices(totalCount);
  std::iota(indices.begin(), indices.end(), 0);
  std::vector<int> scratch;
  buildRecursive(root, indices, scratch, nullptr);

  // BoidメモリーとActiveNeighborsを初期化
  initializeBoidMemories(globalSpeciesParams);
}

// BoidSimulation::setFlockSize
void BoidSimulation::setFlockSize(int newSize, float posRange, float velRange) {
  const auto &globalSpeciesParams = speciesParams_;
  int current = static_cast<int>(buf.positions.size());

  // 個体を減らす
  if (newSize < current) {
    buf.positions.resize(newSize);
    buf.positionsWrite.resize(newSize);
    buf.velocities.resize(newSize);
    buf.velocitiesWrite.resize(newSize);
    buf.accelerations.resize(newSize);
    buf.angularVelocities.resize(newSize);
    buf.obstacleAvoidanceTangents.resize(newSize);
    buf.obstacleAvoidanceIds.resize(newSize, -1);
    buf.ids.resize(newSize);
    buf.stresses.resize(newSize);
    buf.speciesIds.resize(newSize);
    buf.orientations.resize(newSize);
    buf.orientationsWrite.resize(newSize);
    buf.predatorTargetIndices.resize(newSize, -1);
    buf.predatorTargetTimers.resize(newSize, 0.0f);
    buf.predatorRestTimers.resize(newSize, 0.0f);
    buf.predatorChaseTimers.resize(newSize, 0.0f);
  }
  // 個体を増やす
  else if (newSize > current) {
    int addN = newSize - current;
    buf.reserveAll(newSize);

    std::uniform_real_distribution<float> posDist(-posRange, posRange);
    std::uniform_real_distribution<float> velDist(-velRange, velRange);

    for (int k = 0; k < addN; ++k) {
      int i = current + k;
      const glm::vec3 pos =
        glm::vec3(posDist(randomEngine_), posDist(randomEngine_), posDist(randomEngine_));
      const glm::vec3 vel =
        glm::vec3(velDist(randomEngine_), velDist(randomEngine_), velDist(randomEngine_));
      buf.positions.push_back(pos);
      buf.positionsWrite.push_back(pos);
      buf.velocities.push_back(vel);
      buf.velocitiesWrite.push_back(vel);
      buf.accelerations.push_back(glm::vec3(0.0f));
      buf.angularVelocities.push_back(glm::vec3(0.0f));
      buf.obstacleAvoidanceTangents.push_back(glm::vec3(0.0f));
      buf.obstacleAvoidanceIds.push_back(-1);
      buf.ids.push_back(i);
      buf.stresses.push_back(0.0f);
      buf.speciesIds.push_back(0);
      buf.orientations.push_back(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
      buf.orientationsWrite.push_back(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
      buf.predatorTargetIndices.push_back(-1);
      buf.predatorTargetTimers.push_back(0.0f);
      buf.predatorRestTimers.push_back(0.0f);
      buf.predatorChaseTimers.push_back(0.0f);
    }

    // 追加生成時も平均速度の偏りが出ると、群れ全体が一方向へ流れやすい。
    // 既存個体も含めた全体平均を引いて、並進ドリフトを抑える。
    if (!buf.velocities.empty()) {
      glm::vec3 velocitySum(0.0f);
      for (const auto &v : buf.velocities) {
        velocitySum += v;
      }
      const glm::vec3 meanVelocity = velocitySum / float(buf.velocities.size());
      for (auto &v : buf.velocities) {
        v -= meanVelocity;
      }
      // velocitiesWrite は後段の syncWriteFromRead() で同期される。
    }

  }

  // ルートが中央バッファを指していることを保証
  if (!root)
    root = getUnitFromPool();
  root->simulation = this;
  root->buf = &buf;

  // 再構築
  build();

  // 新しいサイズに合わせて SOA バッファメモリを再初期化
  if (!globalSpeciesParams.empty()) {
    initializeBoidMemories(globalSpeciesParams);
  }

  buf.syncWriteFromRead();
  setRenderPointersToReadBuffers();
}

void BoidSimulation::collectLeaves(const BoidUnit *node,
                             std::vector<BoidUnit *> &leaves) const {
  if (!node)
    return;
  // children配列の中身がnullptrでないかチェック
  if (node->isBoidUnit()) {
    leaves.push_back(const_cast<BoidUnit *>(node));
  } else {
    for (const auto *child : node->children) {
      if (child)
        collectLeaves(child, leaves);
    }
  }
}

std::unordered_map<int, int> BoidSimulation::collectBoidUnitMapping() {
  std::unordered_map<int, int> boidUnitMapping;

  std::stack<BoidUnit *> stack;
  stack.push(root);

  while (!stack.empty()) {
    BoidUnit *current = stack.top();
    stack.pop();

    if (current->isBoidUnit()) {
      for (int boidIdx : current->indices) {
        boidUnitMapping[boidIdx] =
            current->id; // BoidのインデックスとユニットIDを対応付け
      }
    } else {
      for (BoidUnit *child : current->children) {
        stack.push(child);
      }
    }
  }

  return boidUnitMapping;
}

uintptr_t BoidSimulation::getPositionsPtr() {
  if (!renderPositionsPtr_ && !buf.positions.empty()) {
    setRenderPointersToReadBuffers();
  }
  return renderPositionsPtr_;
}

uintptr_t BoidSimulation::getVelocitiesPtr() {
  if (!renderVelocitiesPtr_ && !buf.velocities.empty()) {
    setRenderPointersToReadBuffers();
  }
  return renderVelocitiesPtr_;
}
uintptr_t BoidSimulation::getOrientationsPtr() {
  if (!renderOrientationsPtr_ && !buf.orientations.empty()) {
    setRenderPointersToReadBuffers();
  }
  return renderOrientationsPtr_;
}
int BoidSimulation::getBoidCount() const {
  return static_cast<int>(buf.positions.size());
}

// Boidごとの近傍容量をspecies設定から作り、有効entryを空にする。
void BoidSimulation::initializeBoidMemories(
    const std::vector<SpeciesParams> &speciesParamsList) {
  const std::size_t totalCount = buf.positions.size();
  buf.neighborOffsets.resize(totalCount + 1);
  buf.neighborCounts.assign(totalCount, 0);
  buf.neighborOffsets[0] = 0;

  if (speciesParamsList.empty()) {
    logger::log("Warning: speciesParamsList is empty, using default values");
  }

  for (std::size_t boidIndex = 0; boidIndex < totalCount; ++boidIndex) {
    const int speciesId = buf.speciesIds[boidIndex];
    int maxNeighbors = 4;
    if (!speciesParamsList.empty() && speciesId >= 0 &&
        speciesId < static_cast<int>(speciesParamsList.size())) {
      maxNeighbors = speciesParamsList[speciesId].maxNeighbors;
    }
    maxNeighbors = glm::clamp(
        maxNeighbors, 0, static_cast<int>(SoABuffers::NeighborSlotCount));
    buf.neighborOffsets[boidIndex + 1] =
        buf.neighborOffsets[boidIndex] + static_cast<std::size_t>(maxNeighbors);
  }

  buf.neighborEntries.assign(buf.neighborOffsets.back(), {});
}

void BoidSimulation::remapTreeIndices(
    BoidUnit *node, const std::vector<int> &oldToNew) {
  if (!node) {
    return;
  }
  for (int &index : node->indices) {
    if (index >= 0 && index < static_cast<int>(oldToNew.size())) {
      index = oldToNew[index];
    }
  }
  for (BoidUnit *child : node->children) {
    remapTreeIndices(child, oldToNew);
  }
}

bool BoidSimulation::validateReorderedState(const SoABuffers &before) const {
  const int count = static_cast<int>(buf.positions.size());
  const auto samePermuted = [&](const auto &oldValues, const auto &newValues) {
    if (oldValues.size() != newValues.size()) {
      return false;
    }
    using Value = typename std::decay_t<decltype(oldValues)>::value_type;
    for (int oldIndex = 0; oldIndex < count; ++oldIndex) {
      const int newIndex = reorderOldToNew_[oldIndex];
      if (newIndex < 0 || newIndex >= count ||
          std::memcmp(&oldValues[oldIndex], &newValues[newIndex],
                      sizeof(Value)) != 0) {
        return false;
      }
    }
    return true;
  };

  if (!samePermuted(before.positions, buf.positions) ||
      !samePermuted(before.velocities, buf.velocities) ||
      !samePermuted(before.accelerations, buf.accelerations) ||
      !samePermuted(before.obstacleAvoidanceTangents,
                    buf.obstacleAvoidanceTangents) ||
      !samePermuted(before.obstacleAvoidanceIds, buf.obstacleAvoidanceIds) ||
      !samePermuted(before.orientations, buf.orientations) ||
      !samePermuted(before.predatorInfluences, buf.predatorInfluences) ||
      !samePermuted(before.angularVelocities, buf.angularVelocities) ||
      !samePermuted(before.ids, buf.ids) ||
      !samePermuted(before.stresses, buf.stresses) ||
      !samePermuted(before.speciesIds, buf.speciesIds) ||
      !samePermuted(before.predatorTargetTimers, buf.predatorTargetTimers) ||
      !samePermuted(before.predatorRestTimers, buf.predatorRestTimers) ||
      !samePermuted(before.predatorChaseTimers, buf.predatorChaseTimers) ||
      !samePermuted(before.predatorApproachDirs, buf.predatorApproachDirs) ||
      !samePermuted(before.predatorDisengageDirs, buf.predatorDisengageDirs) ||
      !samePermuted(before.predatorThreats, buf.predatorThreats)) {
    return false;
  }

  for (int oldIndex = 0; oldIndex < count; ++oldIndex) {
    const int newIndex = reorderOldToNew_[oldIndex];
    const int oldTarget = before.predatorTargetIndices[oldIndex];
    const int expectedTarget =
        oldTarget >= 0 && oldTarget < count ? reorderOldToNew_[oldTarget] : -1;
    if (buf.predatorTargetIndices[newIndex] != expectedTarget) {
      return false;
    }

    const std::size_t oldBegin = before.neighborOffsets[oldIndex];
    const std::size_t newBegin = buf.neighborOffsets[newIndex];
    const uint8_t active = before.neighborCounts[oldIndex];
    if (buf.neighborCounts[newIndex] != active) {
      return false;
    }
    for (uint8_t entryIndex = 0; entryIndex < active; ++entryIndex) {
      const auto &oldEntry = before.neighborEntries[oldBegin + entryIndex];
      const auto &newEntry = buf.neighborEntries[newBegin + entryIndex];
      const int expectedNeighbor =
          oldEntry.index >= 0 && oldEntry.index < count
              ? reorderOldToNew_[oldEntry.index]
              : -1;
      if (newEntry.index != expectedNeighbor || newEntry.age != oldEntry.age ||
          newEntry.slot != oldEntry.slot) {
        return false;
      }
    }
  }
  return true;
}

bool BoidSimulation::reorderStorageByLeafOrder() {
  const int count = static_cast<int>(buf.positions.size());
  const int speciesCount = static_cast<int>(speciesParams_.size());
  if (!root || count <= 1 || speciesCount <= 0) {
    return false;
  }

  std::unique_ptr<SoABuffers> validationBefore;
  if (reorderValidationEnabled_) {
    validationBefore = std::make_unique<SoABuffers>(buf);
  }

  reorderOldToNew_.assign(count, -1);
  reorderNewToOld_.assign(count, -1);
  reorderSpeciesBegin_.assign(speciesCount, -1);
  reorderSpeciesCount_.assign(speciesCount, 0);
  if (reorderSpeciesOrder_.size() != static_cast<std::size_t>(speciesCount)) {
    reorderSpeciesOrder_.resize(speciesCount);
  }
  for (auto &order : reorderSpeciesOrder_) {
    order.clear();
  }

  for (int oldIndex = 0; oldIndex < count; ++oldIndex) {
    const int sid = buf.speciesIds[oldIndex];
    if (sid < 0 || sid >= speciesCount) {
      return false;
    }
    if (reorderSpeciesBegin_[sid] < 0) {
      reorderSpeciesBegin_[sid] = oldIndex;
    }
    ++reorderSpeciesCount_[sid];
  }

  // 既存のspecies partition（predator末尾を含む）が連続であることを確認する。
  for (int sid = 0; sid < speciesCount; ++sid) {
    const int begin = reorderSpeciesBegin_[sid];
    const int speciesBoids = reorderSpeciesCount_[sid];
    if (speciesBoids == 0) {
      continue;
    }
    if (begin < 0 || begin + speciesBoids > count) {
      return false;
    }
    reorderSpeciesOrder_[sid].reserve(speciesBoids);
    for (int index = begin; index < begin + speciesBoids; ++index) {
      if (buf.speciesIds[index] != sid) {
        return false;
      }
    }
  }

  treeSpatialIndex_.forEachGroup([&](const SpatialGroup &group) {
    for (std::size_t i = 0; i < group.count; ++i) {
      const int oldIndex = group.indices[i];
      if (oldIndex < 0 || oldIndex >= count) {
        continue;
      }
      const int sid = buf.speciesIds[oldIndex];
      reorderSpeciesOrder_[sid].push_back(oldIndex);
    }
  });

  for (int sid = 0; sid < speciesCount; ++sid) {
    const auto &order = reorderSpeciesOrder_[sid];
    if (order.size() != static_cast<std::size_t>(reorderSpeciesCount_[sid])) {
      return false;
    }
    const int begin = reorderSpeciesBegin_[sid];
    for (std::size_t offset = 0; offset < order.size(); ++offset) {
      const int oldIndex = order[offset];
      const int newIndex = begin + static_cast<int>(offset);
      if (reorderOldToNew_[oldIndex] >= 0) {
        return false;
      }
      reorderOldToNew_[oldIndex] = newIndex;
      reorderNewToOld_[newIndex] = oldIndex;
    }
  }

  const auto permute = [&](auto &source, auto &scratch) {
    scratch.resize(source.size());
    for (int newIndex = 0; newIndex < count; ++newIndex) {
      scratch[newIndex] = source[reorderNewToOld_[newIndex]];
    }
    source.swap(scratch);
  };
  const auto gatherInto = [&](const auto &source, auto &destination) {
    for (int newIndex = 0; newIndex < count; ++newIndex) {
      destination[newIndex] = source[reorderNewToOld_[newIndex]];
    }
  };

  // kinematics正常完了後のWrite側はinactiveで、次のstepでは全要素が上書きされる。
  // 現在のRead stateを直接gatherし、swapしてreorder後のRead側にする。
  gatherInto(buf.positions, buf.positionsWrite);
  gatherInto(buf.velocities, buf.velocitiesWrite);
  gatherInto(buf.orientations, buf.orientationsWrite);
  buf.swapReadWrite();

  permute(buf.accelerations, reorderScratch_.accelerations);
  permute(buf.obstacleAvoidanceTangents,
          reorderScratch_.obstacleAvoidanceTangents);
  permute(buf.obstacleAvoidanceIds, reorderScratch_.obstacleAvoidanceIds);
  permute(buf.predatorInfluences, reorderScratch_.predatorInfluences);
  permute(buf.angularVelocities, reorderScratch_.angularVelocities);
  permute(buf.ids, reorderScratch_.ids);
  permute(buf.stresses, reorderScratch_.stresses);
  permute(buf.speciesIds, reorderScratch_.speciesIds);
  permute(buf.predatorTargetIndices, reorderScratch_.predatorTargetIndices);
  permute(buf.predatorTargetTimers, reorderScratch_.predatorTargetTimers);
  permute(buf.predatorRestTimers, reorderScratch_.predatorRestTimers);
  permute(buf.predatorChaseTimers, reorderScratch_.predatorChaseTimers);
  permute(buf.predatorApproachDirs, reorderScratch_.predatorApproachDirs);
  permute(buf.predatorDisengageDirs, reorderScratch_.predatorDisengageDirs);
  permute(buf.predatorThreats, reorderScratch_.predatorThreats);

  for (int &target : buf.predatorTargetIndices) {
    if (target >= 0 && target < count) {
      target = reorderOldToNew_[target];
    } else {
      target = -1;
    }
  }

  reorderScratch_.neighborCounts.resize(buf.neighborCounts.size());
  reorderScratch_.neighborEntries.resize(buf.neighborEntries.size());
  for (int newIndex = 0; newIndex < count; ++newIndex) {
    const int oldIndex = reorderNewToOld_[newIndex];
    const std::size_t oldBegin = buf.neighborOffsets[oldIndex];
    const std::size_t oldEnd = buf.neighborOffsets[oldIndex + 1];
    const std::size_t newBegin = buf.neighborOffsets[newIndex];
    const std::size_t newEnd = buf.neighborOffsets[newIndex + 1];
    if (oldEnd - oldBegin != newEnd - newBegin) {
      return false;
    }
    const uint8_t active = buf.neighborCounts[oldIndex];
    reorderScratch_.neighborCounts[newIndex] = active;
    for (uint8_t entryIndex = 0; entryIndex < active; ++entryIndex) {
      auto entry = buf.neighborEntries[oldBegin + entryIndex];
      if (entry.index >= 0 && entry.index < count) {
        entry.index = reorderOldToNew_[entry.index];
      } else {
        entry.index = -1;
      }
      reorderScratch_.neighborEntries[newBegin + entryIndex] = entry;
    }
  }
  buf.neighborCounts.swap(reorderScratch_.neighborCounts);
  buf.neighborEntries.swap(reorderScratch_.neighborEntries);

  remapTreeIndices(root, reorderOldToNew_);
  if (behaviorInspectorIndex_ >= 0 && behaviorInspectorIndex_ < count) {
    behaviorInspectorIndex_ = reorderOldToNew_[behaviorInspectorIndex_];
    behaviorInspectorBuffer_[1] = static_cast<float>(behaviorInspectorIndex_);
  }
  setRenderPointersToReadBuffers();
  if (validationBefore && !validateReorderedState(*validationBefore)) {
    ++reorderValidationFailures_;
  }
  return true;
}

void BoidSimulation::collectLeavesForCache(BoidUnit *node, BoidUnit *parent) {
  if (!node)
    return;

  if (node->isBoidUnit()) {
    leafCache.push_back(LeafCacheEntry{node, parent});
    return;
  }

  for (auto *child : node->children) {
    if (child)
      collectLeavesForCache(child, node);
  }
}

void BoidSimulation::setUnitSimpleDensity(int unitId, float value) {
  if (unitId < 0) {
    return;
  }
  const std::size_t index = static_cast<std::size_t>(unitId);
  if (unitSimpleDensities.size() <= index) {
    unitSimpleDensities.resize(index + 1, 0.0f);
  }
  unitSimpleDensities[index] = value;
}

uintptr_t BoidSimulation::getUnitSimpleDensityPtr() {
  markDebugRequest(kDebugRequestUnitSimpleDensity);
  if (unitSimpleDensities.empty()) {
    return 0;
  }
  return reinterpret_cast<uintptr_t>(unitSimpleDensities.data());
}

int BoidSimulation::getUnitSimpleDensityCount() const {
  return static_cast<int>(unitSimpleDensities.size());
}

bool BoidSimulation::isUnitSimpleDensityRequested() const {
  return (frameCount - debugLastRequestFrame_) <= kDebugRequestKeepAliveFrames &&
         (debugRequestBits_ & kDebugRequestUnitSimpleDensity) != 0;
}

namespace {

// 32点程度の近傍グラフを高速にまとめるための簡易Union-Find。
struct SmallUnionFind {
  int parent[32];
  int rank[32];
  int count = 0;

  void init(int n) {
    count = n;
    for (int i = 0; i < n; ++i) {
      parent[i] = i;
      rank[i] = 0;
    }
  }

  int find(int x) {
    int p = parent[x];
    while (p != parent[p]) {
      p = parent[p];
    }
    while (x != parent[x]) {
      int next = parent[x];
      parent[x] = p;
      x = next;
    }
    return p;
  }

  void unite(int a, int b) {
    int ra = find(a);
    int rb = find(b);
    if (ra == rb) {
      return;
    }
    if (rank[ra] < rank[rb]) {
      parent[ra] = rb;
    } else if (rank[ra] > rank[rb]) {
      parent[rb] = ra;
    } else {
      parent[rb] = ra;
      rank[ra] += 1;
    }
  }
};

struct SchoolComponent {
  glm::vec3 sumPos = glm::vec3(0.0f);
  glm::vec3 sumVel = glm::vec3(0.0f);
  float sumWeight = 0.0f;
  float radius = 1.0f;
  int memberCount = 0;
};

} // namespace

void BoidSimulation::updateSpeciesSchoolClusters(float dt) {
  const auto &globalSpeciesParams = speciesParams_;
  const std::size_t speciesCount = globalSpeciesParams.size();
  if (speciesCount == 0) {
    speciesSchoolClusters.clear();
    // 中身が変わったので次回JS読み取り時に再パックする
    speciesSchoolClusterBufferDirty = true;
    return;
  }
  if (speciesSchoolClusters.size() != speciesCount) {
    speciesSchoolClusters.assign(speciesCount, {});
  }

  const float safeDt = glm::clamp(dt, 1e-3f, 0.25f);
  // 旧実装の 3 frame ごとの係数を基準に、経過時間へ変換する。
  constexpr float kReferenceBaseAlpha = 0.01f;

  // species ごとに「小クラスター集合」をまとめて上位クラスタを推定
  for (std::size_t sid = 0; sid < speciesCount; ++sid) {
    auto &schools = speciesSchoolClusters[sid];
    const auto &smallClusters = speciesClusters[sid];
    const SpeciesParams &params = globalSpeciesParams[sid];

    // 前回速度で中心を等速移流し、移動する群れへの追従遅れを補う。
    // 後段の EMA とステップ制限は、この予測中心を測定値で補正する。
    for (auto &school : schools) {
      if (school.active) {
        school.center += school.avgVelocity * safeDt;
      }
    }

    // active な小クラスターをインデックス化（最大 32 前提）
    int activeIndices[32];
    int activeCount = 0;
    for (int i = 0; i < static_cast<int>(smallClusters.size()) && activeCount < 32; ++i) {
      const auto &c = smallClusters[i];
      if (!isFreshCluster(c, simulationTimeSeconds_,
                          kClusterDebugMaxStaleSeconds,
                          kClusterDebugMinWeight)) {
        continue;
      }
      activeIndices[activeCount++] = i;
    }

    // 入力が無い場合は既存のschoolを減衰
    if (activeCount <= 0) {
      for (auto &s : schools) {
        if (!s.active) {
          continue;
        }
        const float referenceRetention =
            glm::clamp(1.0f - kReferenceBaseAlpha * 1.4f, 0.0f, 1.0f);
        s.weight *= retentionForElapsed(referenceRetention, safeDt);
        if ((simulationTimeSeconds_ - s.lastUpdateTimeSeconds) >
                kClusterRetainSeconds ||
            s.weight < 0.25f) {
          s.active = false;
        }
      }
      continue;
    }

    // 近接グラフを作り、連結成分（=密集塊）を抽出
    SmallUnionFind uf;
    uf.init(activeCount);

    for (int a = 0; a < activeCount; ++a) {
      const auto &ca = smallClusters[activeIndices[a]];
      const float ra = glm::max(ca.radius, 0.5f);
      for (int b = a + 1; b < activeCount; ++b) {
        const auto &cb = smallClusters[activeIndices[b]];
        const float rb = glm::max(cb.radius, 0.5f);
        const glm::vec3 diff = cb.center - ca.center;
        const float distSq = glm::dot(diff, diff);
        const float link = glm::clamp(kSchoolLinkScale * (ra + rb), 1.0f, 600.0f);
        if (distSq <= link * link) {
          uf.unite(a, b);
        }
      }
    }

    // root -> componentId へ詰め替え（最大32なので配列で十分）
    int rootToComponent[32];
    for (int i = 0; i < 32; ++i) {
      rootToComponent[i] = -1;
    }
    SchoolComponent components[32];
    int componentCount = 0;

    for (int a = 0; a < activeCount; ++a) {
      const int root = uf.find(a);
      int cid = rootToComponent[root];
      if (cid < 0) {
        cid = componentCount++;
        rootToComponent[root] = cid;
        components[cid] = SchoolComponent{};
      }
      const auto &c = smallClusters[activeIndices[a]];
      const float w = glm::clamp(c.weight, 0.25f, 50000.0f);
      components[cid].sumPos += c.center * w;
      components[cid].sumVel += c.avgVelocity * w;
      components[cid].sumWeight += w;
      components[cid].memberCount += 1;
      // radius は後で中心が決まってから再計算したいが、まずは下限を確保
      components[cid].radius = glm::max(components[cid].radius, c.radius);
    }

    // component の中心・半径を確定
    glm::vec3 compCenter[32];
    glm::vec3 compVel[32];
    float compRadius[32];
    float compWeight[32];
    int compMembers[32];

    for (int c = 0; c < componentCount; ++c) {
      const float invW = components[c].sumWeight > 1e-6f ? (1.0f / components[c].sumWeight) : 0.0f;
      compCenter[c] = components[c].sumPos * invW;
      compVel[c] = components[c].sumVel * invW;
      compWeight[c] = components[c].sumWeight;
      compMembers[c] = components[c].memberCount;

      float r = 0.5f;
      // 成分に属する小クラスターから外接半径を取る
      for (int a = 0; a < activeCount; ++a) {
        const int root = uf.find(a);
        const int cid = rootToComponent[root];
        if (cid != c) {
          continue;
        }
        const auto &sc = smallClusters[activeIndices[a]];
        const float dist = glm::length(sc.center - compCenter[c]);
        r = glm::max(r, dist + glm::max(sc.radius, 0.5f));
      }

      // 大クラスターは“群れの中心”として使うので、極端にデカい値は安全側にクランプ
      // （追跡が暴れていた場合でも boid が無限遠の中心を追わないようにする）
      compRadius[c] = glm::clamp(r, 1.0f, glm::max(params.cohesionRange * 6.0f, 60.0f));
    }

    // 既存 school とのマッチング（近い中心へ割り当て）
    bool schoolUsed[64];
    for (int i = 0; i < static_cast<int>(schools.size()) && i < 64; ++i) {
      schoolUsed[i] = false;
    }

    for (int c = 0; c < componentCount; ++c) {
      // ノイズ成分を弾く：単独/疎な成分は school へ昇格させない。
      const bool weakSingleton = compMembers[c] <= 1 && compWeight[c] < 240.0f;
      const bool looseComponent =
          compMembers[c] < 3 &&
          compRadius[c] > glm::max(params.cohesionRange * 1.35f, 40.0f);
      if (weakSingleton || looseComponent) {
        continue;
      }

      int best = -1;
      float bestDistSq = std::numeric_limits<float>::max();

      for (int s = 0; s < static_cast<int>(schools.size()); ++s) {
        auto &school = schools[s];
        if (!school.active || schoolUsed[s]) {
          continue;
        }
        const glm::vec3 diff = compCenter[c] - school.center;
        const float distSq = glm::dot(diff, diff);
        // 半径ベースで「同一群れ」とみなす許容距離を決める
        const float match = glm::clamp((compRadius[c] + school.radius) * 0.85f, 2.0f, 600.0f);
        if (distSq > match * match) {
          continue;
        }
        if (distSq < bestDistSq) {
          bestDistSq = distSq;
          best = s;
        }
      }

      const float referenceHitAlpha = glm::clamp(
          kReferenceBaseAlpha *
              (0.35f + 0.10f * static_cast<float>(
                                   glm::clamp(compMembers[c], 1, 8))),
          0.03f, 0.35f);
      if (best >= 0) {
        auto &school = schools[best];
        schoolUsed[best] = true;
        const float componentReliability = glm::clamp(
          0.16f * static_cast<float>(glm::clamp(compMembers[c], 1, 6)) +
            0.0007f * compWeight[c],
          0.0f, 1.0f);
        const float referenceConfidenceAlpha = glm::clamp(
            kReferenceBaseAlpha * kSchoolConfidenceRiseScale, 0.03f, 0.10f);
        school.trackingConfidence = glm::mix(
          school.trackingConfidence, componentReliability,
          alphaForElapsed(referenceConfidenceAlpha, safeDt));
        const float centerAcceptance =
          glm::smoothstep(0.20f, 0.85f, school.trackingConfidence);

        const glm::vec3 previousCenter = school.center;
        const float referenceCenterAlpha =
            glm::max(referenceHitAlpha * centerAcceptance, 0.008f);
        glm::vec3 nextCenter = glm::mix(
          school.center, compCenter[c],
          alphaForElapsed(referenceCenterAlpha, safeDt));
        const glm::vec3 centerDelta = nextCenter - previousCenter;
        const float centerDeltaLen2 = glm::dot(centerDelta, centerDelta);
        const float maxCenterStep = glm::max(
          compRadius[c] * kSchoolCenterMaxStepRadiusScale *
            glm::mix(0.35f, 1.0f, centerAcceptance),
          glm::max(params.maxSpeed, 0.05f) * safeDt *
            kSchoolCenterMaxStepSpeedScale *
            glm::mix(0.35f, 1.0f, centerAcceptance));
        if (centerDeltaLen2 > maxCenterStep * maxCenterStep) {
          nextCenter = previousCenter +
                 centerDelta * (maxCenterStep / glm::sqrt(centerDeltaLen2));
        }
        school.center = nextCenter;

        school.avgVelocity = glm::mix(
            school.avgVelocity, compVel[c], alphaForElapsed(0.10f, safeDt));
        school.radius = glm::mix(
            school.radius, compRadius[c], alphaForElapsed(0.14f, safeDt));
        school.weight = glm::mix(
            school.weight, compWeight[c], alphaForElapsed(0.12f, safeDt));
        school.lastUpdateTimeSeconds = simulationTimeSeconds_;
        school.active = true;
      } else {
        // 新規 school 作成 or 弱いものと置換
        BoidSimulation::SpeciesSchoolCluster school;
        school.center = compCenter[c];
        school.avgVelocity = compVel[c];
        school.radius = compRadius[c];
        school.weight = compWeight[c];
        school.trackingConfidence = glm::clamp(
          0.08f + 0.12f * static_cast<float>(glm::clamp(compMembers[c], 1, 4)),
          0.0f, 0.45f);
        school.lastUpdateTimeSeconds = simulationTimeSeconds_;
        school.active = true;

        if (schools.size() < static_cast<std::size_t>(kMaxSchoolsPerSpecies)) {
          schools.push_back(school);
        } else if (!schools.empty()) {
          int weakest = 0;
          float weakestScore = std::numeric_limits<float>::max();
          for (int s = 0; s < static_cast<int>(schools.size()); ++s) {
            const float staleSeconds =
                simulationTimeSeconds_ - schools[s].lastUpdateTimeSeconds;
            const float candidateScore = staleSeconds > kClusterDebugMaxStaleSeconds
                                             ? -staleSeconds
                                             : schools[s].weight;
            if (candidateScore < weakestScore) {
              weakestScore = candidateScore;
              weakest = s;
            }
          }
          const float staleSeconds =
              simulationTimeSeconds_ - schools[weakest].lastUpdateTimeSeconds;
          const bool replaceAllowed =
              staleSeconds >= kSchoolReplaceMinStaleSeconds ||
              schools[weakest].weight < kClusterDebugMinWeight;
          if (replaceAllowed) {
            school.center = schools[weakest].center;
            school.avgVelocity = glm::vec3(0.0f);
            school.radius = glm::mix(schools[weakest].radius, compRadius[c], 0.10f);
            school.weight = glm::mix(schools[weakest].weight, compWeight[c], 0.10f);
            school.trackingConfidence = 0.08f;
            schools[weakest] = school;
          }
        }
      }
    }

    // 更新されなかった school は減衰
    for (auto &s : schools) {
      if (!s.active) {
        continue;
      }
      const float staleSeconds =
          simulationTimeSeconds_ - s.lastUpdateTimeSeconds;
      if (staleSeconds <= 0.0f) {
        continue;
      }
      // 直近でヒットしていない場合は徐々に弱める
      if (staleSeconds > 2.0f * kReferenceFrameSeconds) {
        const float referenceWeightRetention =
            glm::clamp(1.0f - kReferenceBaseAlpha * 1.2f, 0.0f, 1.0f);
        const float referenceConfidenceRetention = glm::clamp(
            1.0f - kReferenceBaseAlpha * kSchoolConfidenceDecayScale,
            0.92f, 0.995f);
        s.weight *= retentionForElapsed(referenceWeightRetention, safeDt);
        s.trackingConfidence *=
            retentionForElapsed(referenceConfidenceRetention, safeDt);
      }
      if (staleSeconds > kClusterRetainSeconds || s.weight < 0.25f) {
        s.active = false;
        s.trackingConfidence = 0.0f;
      }
    }

    // 等速予測した中心を後退させないよう、共有ドリフト補正は適用しない。

    std::stable_sort(
        schools.begin(), schools.end(),
        [&](const SpeciesSchoolCluster &a, const SpeciesSchoolCluster &b) {
          if (a.active != b.active) {
            return a.active && !b.active;
          }
          if (a.lastUpdateTimeSeconds != b.lastUpdateTimeSeconds) {
            return a.lastUpdateTimeSeconds > b.lastUpdateTimeSeconds;
          }
          return a.weight > b.weight;
        });
  }

  // 中身が更新されたので、次に JS が読むタイミングで再パックする
  speciesSchoolClusterBufferDirty = true;
}

const std::vector<BoidSimulation::SpeciesSchoolCluster> *
BoidSimulation::getSpeciesSchoolClusters(int speciesId) const {
  if (speciesId < 0 ||
      speciesId >= static_cast<int>(speciesSchoolClusters.size())) {
    return nullptr;
  }
  return &speciesSchoolClusters[speciesId];
}
