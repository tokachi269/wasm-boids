// 群れの挙動を数値化する観測専用ツール。
// シミュレーションの状態は読むだけで、乱数・更新順・定数を変えない。
// 使い方: behavior_evaluation seed=1 seconds=60 species0.count=5000 tuning.threatDecay=2 ...
#include "boids_parallel_config.h"
#include "boids_simulation.h"
#include "scale_utils.h"
#include "simulation_tuning.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <glm/glm.hpp>
#include <glm/gtx/norm.hpp>
#include <iostream>
#include <map>
#include <numeric>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

constexpr float kDt = 1.0f / 60.0f;
constexpr int kSampleStride = 30; // 0.5秒ごとに群れ全体を観測する
constexpr int kNeighborCount = 6;
constexpr int kSampledFish = 250;
constexpr float kAlarmedThreat = 0.15f; // これを超えたら警戒中とみなす

double percentile(std::vector<double> values, double fraction) {
  if (values.empty()) return 0.0;
  const auto index = static_cast<std::size_t>(
      fraction * static_cast<double>(values.size() - 1));
  std::nth_element(values.begin(), values.begin() + index, values.end());
  return values[index];
}

double mean(const std::vector<double> &values) {
  double sum = 0.0;
  for (double v : values) sum += v;
  return values.empty() ? 0.0 : sum / static_cast<double>(values.size());
}

double deviation(const std::vector<double> &values) {
  const double m = mean(values);
  double sum = 0.0;
  for (double v : values) sum += (v - m) * (v - m);
  return values.empty() ? 0.0
                        : std::sqrt(sum / static_cast<double>(values.size()));
}

struct SchoolShape {
  int groups = 0;            // 全体の5%以上を含む塊の数
  double largestShare = 0.0; // 最大の塊に含まれる割合
  double milling = 0.0;      // 最大の塊が中心軸まわりに回る度合い (0〜1)
  double groupMilling = 0.0; // 各塊が自分の中心まわりに回る度合いの、匹数による平均
  double polarization = 0.0; // 最大の塊が同じ向きへ進む度合い (0〜1)
  glm::vec3 center{0.0f};    // 最大の塊の重心
};

// kGroupLink 以内でつながる魚を1つの塊とみなす。
template <typename Vectors>
SchoolShape measureShape(const Vectors &positions,
                         const Vectors &velocities,
                         const std::vector<int> &prey) {
  constexpr float kGroupLink = 0.6f;
  const auto keyOf = [](int x, int y, int z) {
    return (int64_t(x + 100000) << 42) | (int64_t(y + 100000) << 21) |
           int64_t(z + 100000);
  };
  const auto cellOf = [&](const glm::vec3 &p) {
    return glm::ivec3(glm::floor(p / kGroupLink));
  };
  std::vector<int> parent(prey.size());
  std::iota(parent.begin(), parent.end(), 0);
  const auto rootOf = [&](int i) {
    while (parent[i] != i) i = parent[i] = parent[parent[i]];
    return i;
  };
  std::unordered_map<int64_t, std::vector<int>> cells;
  for (int i = 0; i < int(prey.size()); ++i) {
    const glm::vec3 &p = positions[prey[i]];
    const glm::ivec3 cell = cellOf(p);
    for (int x = -1; x <= 1; ++x)
      for (int y = -1; y <= 1; ++y)
        for (int z = -1; z <= 1; ++z) {
          const auto it = cells.find(keyOf(cell.x + x, cell.y + y, cell.z + z));
          if (it == cells.end()) continue;
          for (int other : it->second) {
            if (rootOf(i) != rootOf(other) &&
                glm::distance2(p, positions[prey[other]]) <
                    kGroupLink * kGroupLink)
              parent[rootOf(i)] = rootOf(other);
          }
        }
    cells[keyOf(cell.x, cell.y, cell.z)].push_back(i);
  }
  std::map<int, std::vector<int>> members;
  for (int i = 0; i < int(prey.size()); ++i)
    members[rootOf(i)].push_back(prey[i]);
  SchoolShape shape;
  const std::vector<int> *largest = nullptr;
  for (const auto &[root, group] : members) {
    if (group.size() * 20 >= prey.size()) ++shape.groups;
    if (!largest || group.size() > largest->size()) largest = &group;
  }
  std::size_t grouped = 0;
  for (const auto &[root, group] : members) {
    if (&group != largest && group.size() * 20 < prey.size()) continue;
    glm::vec3 center(0.0f), heading(0.0f), rotation(0.0f);
    for (int i : group) center += positions[i];
    center /= float(group.size());
    for (int i : group) {
      const glm::vec3 radial = positions[i] - center;
      const float radius = glm::length(radial), speed = glm::length(velocities[i]);
      if (radius < 1e-5f || speed < 1e-6f) continue;
      const glm::vec3 direction = velocities[i] / speed;
      heading += direction;
      rotation += glm::cross(radial / radius, direction);
    }
    shape.groupMilling += glm::length(rotation);
    grouped += group.size();
    if (&group != largest) continue;
    shape.center = center;
    shape.milling = glm::length(rotation) / float(group.size());
    shape.polarization = glm::length(heading) / float(group.size());
  }
  shape.groupMilling /= double(grouped);
  shape.largestShare = double(largest->size()) / double(prey.size());
  return shape;
}

using Setter = std::function<void(float)>;

std::map<std::string, Setter> speciesSetters(SpeciesParams &p) {
  return {
      {"count", [&](float v) { p.count = static_cast<int>(v); }},
      {"cohesion", [&](float v) { p.cohesion = v; }},
      {"separation", [&](float v) { p.separation = v; }},
      {"alignment", [&](float v) { p.alignment = v; }},
      {"maxSpeed", [&](float v) { p.maxSpeed = v; }},
      {"minSpeed", [&](float v) { p.minSpeed = v; }},
      {"maxTurnAngle", [&](float v) { p.maxTurnAngle = v; }},
      {"separationRange", [&](float v) { p.separationRange = v; }},
      {"alignmentRange", [&](float v) { p.alignmentRange = v; }},
      {"cohesionRange", [&](float v) { p.cohesionRange = v; }},
      {"maxNeighbors", [&](float v) { p.maxNeighbors = static_cast<int>(v); }},
      {"lambda", [&](float v) { p.lambda = v; }},
      {"torqueStrength", [&](float v) { p.torqueStrength = v; }},
      {"tau", [&](float v) { p.tau = v; }},
      {"horizontalTorque", [&](float v) { p.horizontalTorque = v; }},
      {"predatorAlertRadius", [&](float v) { p.predatorAlertRadius = v; }},
      {"schoolCohesion", [&](float v) { p.schoolCohesion = v; }},
      {"schoolSize", [&](float v) { p.schoolSize = v; }},
      {"wander", [&](float v) { p.wander = v; }},
      {"glide", [&](float v) { p.glide = v; }},
      {"swimRange", [&](float v) { p.swimRange = v; }},
      {"bodyHeadLength", [&](float v) { p.bodyHeadLength = v; }},
      {"bodyTailLength", [&](float v) { p.bodyTailLength = v; }},
      {"bodyRadius", [&](float v) { p.bodyRadius = v; }},
      {"isPredator", [&](float v) { p.isPredator = v != 0.0f; }},
  };
}

std::map<std::string, Setter> tuningSetters(SimulationTuningParams &t) {
  return {
      {"threatDecay", [&](float v) { t.threatDecay = v; }},
      {"maxEscapeWeight", [&](float v) { t.maxEscapeWeight = v; }},
      {"baseEscapeStrength", [&](float v) { t.baseEscapeStrength = v; }},
      {"interactionStepFrames",
       [&](float v) { t.interactionStepFrames = static_cast<int>(v); }},
      {"schoolSightRange", [&](float v) { t.schoolSightRange = v; }},
      {"alarmRelay", [&](float v) { t.alarmRelay = v; }},
      {"startleInterval", [&](float v) { t.startleInterval = v; }},
      {"escapeSpeedScale", [&](float v) { t.escapeSpeedScale = v; }},
      {"softBoundaryRadius", [&](float v) { t.softBoundaryRadius = v; }},
      {"softBoundaryStart", [&](float v) { t.softBoundaryStart = v; }},
      {"softBoundarySteer", [&](float v) { t.softBoundarySteer = v; }},
  };
}

} // namespace

int main(int argc, char **argv) {
  uint32_t seed = 1;
  float seconds = 60.0f;
  bool randomStart = false; // 既定の初速を捨て、ばらばらの向きから始める
  std::vector<SpeciesParams> species;

  for (int i = 1; i < argc; ++i) {
    const std::string argument(argv[i]);
    const std::size_t equal = argument.find('=');
    if (equal == std::string::npos) {
      std::cerr << "Expected key=value: " << argument << '\n';
      return 2;
    }
    const std::string key = argument.substr(0, equal);
    const float value = std::stof(argument.substr(equal + 1));
    const std::size_t dot = key.find('.');
    const std::string owner = key.substr(0, dot);
    const std::string field =
        dot == std::string::npos ? "" : key.substr(dot + 1);
    bool known = true;
    if (key == "seed") {
      seed = static_cast<uint32_t>(value);
    } else if (key == "seconds") {
      seconds = value;
    } else if (key == "randomStart") {
      randomStart = value != 0.0f;
    } else if (owner == "tuning") {
      auto setters = tuningSetters(gSimulationTuning);
      const auto it = setters.find(field);
      known = it != setters.end();
      if (known) it->second(value);
    } else if (owner.rfind("species", 0) == 0 && owner.size() > 7) {
      const auto index = static_cast<std::size_t>(std::stoi(owner.substr(7)));
      if (species.size() <= index) species.resize(index + 1);
      species[index].speciesId = static_cast<int>(index);
      auto setters = speciesSetters(species[index]);
      const auto it = setters.find(field);
      known = it != setters.end();
      if (known) it->second(value);
    } else {
      known = false;
    }
    if (!known) {
      std::cerr << "Unknown key: " << key << '\n';
      return 2;
    }
  }
  if (species.empty()) {
    std::cerr << "No species given\n";
    return 2;
  }
  for (SpeciesParams &params : species) params = scaledParams(params, 1.0f);

  setBoidsMaxTasksOverride(1);
  BoidSimulation simulation;
  simulation.setRandomSeed(seed);
  simulation.setFixedTimeStep(kDt);
  simulation.setMaxBoidsPerUnit(16);
  simulation.initializeBoids(species, 5.0f, 0.025f); // App.vue と同じ初期範囲
  simulation.configureGroundPlane(true, -10.0f, 1.0f, 22.0f, 10.0f);

  const int frames = static_cast<int>(seconds / kDt);
  auto &buffers = simulation.getBuffersMutable();
  const std::size_t count = buffers.positions.size();
  std::vector<glm::vec3> previousDirection(count, glm::vec3(0.0f));
  if (randomStart) {
    std::mt19937 random(seed); // NOSONAR 再現性のための固定seed
    std::normal_distribution<float> normal;
    for (glm::vec3 &velocity : buffers.velocities) {
      const float speed = glm::length(velocity);
      const glm::vec3 direction(normal(random), normal(random), normal(random));
      velocity = direction / glm::max(glm::length(direction), 1e-6f) * speed;
    }
  }

  double convergenceSeconds = -1.0;
  std::vector<double> order, stragglers, centroidDistance, farthest, spread;
  std::vector<double> speeds, turnRates, calmSpeeds, nearSpeeds, clearance;
  std::vector<double> alarmed, alarmedBeyondSight, spacing;
  std::vector<double> groups, largestShare, milling, polarization;
  std::vector<double> groupMilling, millTime, travelTime; // 主な群れが回転・移動していた時間
  double travel = 0.0;                      // 主な群れの重心が動いた距離
  glm::vec3 previousCenter(0.0f);
  // 捕食者を直接見てから警戒が解けるまでの個体。伝わった警戒には数えない。
  std::vector<char> sawPredator(count, 0);
  std::vector<double> mixed; // 主役の群れに混ざってしまった別の種の割合

  for (int frame = 1; frame <= frames; ++frame) {
    simulation.update(kDt);
    std::vector<std::size_t> predatorIndices;
    for (std::size_t i = 0; i < count; ++i) {
      if (species[buffers.speciesIds[i]].isPredator)
        predatorIndices.push_back(i);
    }
    for (std::size_t i = 0; i < count; ++i) {
      const float alert = species[buffers.speciesIds[i]].predatorAlertRadius;
      bool seen = false;
      // 逃避の計算と同じく、捕食者がこれから通る線分までの距離で見る。
      for (const std::size_t p : predatorIndices) {
        const glm::vec3 path = buffers.velocities[p] * kPredatorPathHorizon;
        const glm::vec3 offset = buffers.positions[i] - buffers.positions[p];
        const float along = glm::clamp(
            glm::dot(offset, path) / glm::max(glm::length2(path), 1e-8f), 0.0f,
            1.0f);
        seen |= glm::distance2(offset, path * along) <= alert * alert;
      }
      if (seen)
        sawPredator[buffers.ids[i]] = 1;
      else if (buffers.predatorThreats[i] <= kAlarmedThreat)
        sawPredator[buffers.ids[i]] = 0;
    }
    const bool lateHalf = frame > frames / 2;
    const bool turnSampleStart = frame % kSampleStride == kSampleStride - 6;
    // 旋回は 0.1 秒間の向きの変化で測る。storage の並べ替えに備え stable ID で追う。
    if (turnSampleStart) {
      for (std::size_t i = 0; i < count; ++i) {
        const glm::vec3 v = buffers.velocities[i];
        const float length = glm::length(v);
        previousDirection[buffers.ids[i]] =
            length > 1e-6f ? v / length : glm::vec3(0.0f);
      }
    }
    if (frame % kSampleStride != 0) continue;

    // 採点するのは主役（最初の種）の群れ。別の種は混ざり具合だけを見る。
    std::vector<int> prey, predators, others;
    glm::vec3 centroid(0.0f);
    for (std::size_t i = 0; i < count; ++i) {
      if (species[buffers.speciesIds[i]].isPredator) {
        predators.push_back(static_cast<int>(i));
      } else if (buffers.speciesIds[i] != 0) {
        others.push_back(static_cast<int>(i));
      } else {
        prey.push_back(static_cast<int>(i));
        centroid += buffers.positions[i];
      }
    }
    if (prey.empty()) continue;
    centroid /= static_cast<float>(prey.size());

    const std::size_t step =
        std::max<std::size_t>(1, prey.size() / kSampledFish);
    double localOrder = 0.0;
    int lonely = 0, sampled = 0;
    std::vector<double> neighborSpacing;
    for (std::size_t s = 0; s < prey.size(); s += step) {
      const int self = prey[s];
      const glm::vec3 position = buffers.positions[self];
      std::vector<std::pair<float, int>> distances;
      distances.reserve(prey.size());
      for (int other : prey) {
        if (other != self && buffers.speciesIds[other] == buffers.speciesIds[self]) {
          distances.emplace_back(
              glm::distance2(position, buffers.positions[other]), other);
        }
      }
      if (distances.size() < kNeighborCount) continue;
      std::partial_sort(distances.begin(), distances.begin() + kNeighborCount,
                        distances.end());
      const glm::vec3 v = buffers.velocities[self];
      const float speed = glm::length(v);
      glm::vec3 around(0.0f);
      for (int n = 0; n < kNeighborCount; ++n) {
        const glm::vec3 nv = buffers.velocities[distances[n].second];
        const float ns = glm::length(nv);
        if (ns > 1e-6f) around += nv / ns;
      }
      if (speed > 1e-6f)
        localOrder += glm::dot(v / speed, around / float(kNeighborCount));
      const double third = std::sqrt(distances[2].first);
      neighborSpacing.push_back(std::sqrt(distances[0].first));
      if (third > 2.0) ++lonely;
      ++sampled;
    }
    if (sampled == 0) continue;
    localOrder /= sampled;
    const double lonelyRatio = double(lonely) / sampled;
    if (convergenceSeconds < 0.0 && localOrder > 0.85 && lonelyRatio < 0.03)
      convergenceSeconds = frame * kDt;
    if (!lateHalf) continue;

    const SchoolShape shape =
        measureShape(buffers.positions, buffers.velocities, prey);
    int mixedCount = 0;
    for (int other : others) {
      int near = 0;
      for (int i : prey)
        near += glm::distance2(buffers.positions[other], buffers.positions[i]) < 0.36f;
      mixedCount += near >= kNeighborCount;
    }
    if (!others.empty())
      mixed.push_back(double(mixedCount) / double(others.size()));
    groups.push_back(shape.groups);
    largestShare.push_back(shape.largestShare);
    milling.push_back(shape.milling);
    polarization.push_back(shape.polarization);
    groupMilling.push_back(shape.groupMilling);
    millTime.push_back(shape.milling > 0.5 ? 1.0 : 0.0);
    travelTime.push_back(shape.polarization > 0.7 ? 1.0 : 0.0);
    if (groups.size() > 1) {
      const double moved = glm::distance(shape.center, previousCenter);
      // 主な塊が入れ替わったときの飛びは移動に数えない。
      if (moved < 1.5) travel += moved;
    }
    previousCenter = shape.center;
    order.push_back(localOrder);
    stragglers.push_back(lonelyRatio);
    centroidDistance.push_back(glm::length(centroid));
    spacing.push_back(percentile(neighborSpacing, 0.5));
    std::vector<double> radii;
    double radiusSquared = 0.0;
    int alarmedCount = 0, beyondCount = 0;
    for (std::size_t s = 0; s < prey.size(); ++s) {
      const int i = prey[s];
      const glm::vec3 position = buffers.positions[i];
      radii.push_back(glm::length(position));
      radiusSquared += glm::distance2(position, centroid);
      const glm::vec3 v = buffers.velocities[i];
      // シミュレーション内部の時計は実時間の5倍で進むので、実時間の速度へ直す。
      const double speed = glm::length(v) * 5.0;
      float nearest = 1e9f;
      for (int predator : predators)
        nearest = std::min(nearest,
                           glm::distance(position, buffers.positions[predator]));
      const float alert = species[buffers.speciesIds[i]].predatorAlertRadius;
      if (buffers.predatorThreats[i] > kAlarmedThreat) {
        ++alarmedCount;
        if (!sawPredator[buffers.ids[i]]) ++beyondCount;
      }
      if (nearest < alert * 0.6f) nearSpeeds.push_back(speed);
      if (nearest > alert * 2.0f) calmSpeeds.push_back(speed);
      if (s % step == 0) {
        speeds.push_back(speed);
        if (speed > 1e-6) {
          const glm::vec3 direction = glm::normalize(v);
          const float cosine = glm::clamp(
              glm::dot(direction, previousDirection[buffers.ids[i]]), -1.0f,
              1.0f);
          turnRates.push_back(std::acos(cosine) / (6.0 * kDt));
        }
      }
    }
    farthest.push_back(percentile(radii, 0.999));
    spread.push_back(std::sqrt(radiusSquared / double(prey.size())));
    alarmed.push_back(double(alarmedCount) / double(prey.size()));
    alarmedBeyondSight.push_back(double(beyondCount) / double(prey.size()));
    for (int predator : predators) {
      std::vector<double> d;
      d.reserve(prey.size());
      for (int i : prey)
        d.push_back(glm::distance(buffers.positions[i],
                                  buffers.positions[predator]));
      clearance.push_back(percentile(d, 0.001));
    }
  }

  const double medianSpeed = percentile(speeds, 0.5);
  const double calm = percentile(calmSpeeds, 0.5);
  std::cout << "{\"seed\":" << seed << ",\"seconds\":" << seconds
            << ",\"convergence_s\":" << convergenceSeconds
            << ",\"local_order\":" << mean(order)
            << ",\"straggler_ratio\":" << mean(stragglers)
            << ",\"centroid_distance_max\":" << percentile(centroidDistance, 1.0)
            << ",\"farthest_max\":" << percentile(farthest, 1.0)
            << ",\"spread_mean\":" << mean(spread)
            << ",\"spread_variation\":"
            << (mean(spread) > 0 ? deviation(spread) / mean(spread) : 0)
            << ",\"order_variation\":" << deviation(order)
            << ",\"nearest_spacing\":" << mean(spacing)
            << ",\"speed_median\":" << medianSpeed
            << ",\"speed_variation\":"
            << (mean(speeds) > 0 ? deviation(speeds) / mean(speeds) : 0)
            << ",\"speed_burst\":"
            << (medianSpeed > 0 ? percentile(speeds, 0.99) / medianSpeed : 0)
            << ",\"turn_median\":" << percentile(turnRates, 0.5)
            << ",\"turn_p99\":" << percentile(turnRates, 0.99)
            << ",\"escape_speed_ratio\":"
            << (calm > 0 ? percentile(nearSpeeds, 0.5) / calm : 0)
            << ",\"predator_clearance\":" << mean(clearance)
            << ",\"groups\":" << mean(groups)
            << ",\"largest_share\":" << mean(largestShare)
            << ",\"mixed_ratio\":" << mean(mixed)
            << ",\"milling\":" << mean(milling)
            << ",\"polarization\":" << mean(polarization)
            << ",\"group_milling\":" << mean(groupMilling)
            << ",\"mill_time\":" << mean(millTime)
            << ",\"travel_time\":" << mean(travelTime)
            << ",\"travel_distance\":" << travel
            << ",\"alarmed_ratio\":" << mean(alarmed)
            << ",\"alarm_relay_ratio\":" << mean(alarmedBeyondSight) << "}\n";
  return 0;
}
