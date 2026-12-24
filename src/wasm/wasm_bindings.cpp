#define GLM_ENABLE_EXPERIMENTAL
#include "boids_simulation.h"
#include "boid.h"
#include "steering_environment.h"
#include "species_params.h"
#include "simulation_tuning.h"
#include <glm/glm.hpp>
#include <glm/gtx/norm.hpp>
#include <glm/gtx/rotate_vector.hpp>
#include "scale_utils.h"
#include <stdexcept>
#include <algorithm>
#include <emscripten/bind.h>

using namespace emscripten;

void setGlobalSpeciesParamsFromJS(const std::vector<SpeciesParams>& speciesParamsList, float spatialScale = 1.0f)
{
    for (const auto& params : speciesParamsList) {
        // スケール適用して登録
        BoidSimulation::instance().setGlobalSpeciesParams(scaledParams(params, spatialScale));
    }
}
void callInitBoids(const std::vector<SpeciesParams>& speciesParamsList, float spatialScale = 1.0f, float posRange = 1.0f, float velRange = 1.0f) {
    std::vector<SpeciesParams> scaledList;
    scaledList.reserve(speciesParamsList.size());
    for (const auto& params : speciesParamsList) {
        scaledList.push_back(scaledParams(params, spatialScale));
    }
    BoidSimulation::instance().initializeBoids(scaledList, posRange, velRange);
}

// JavaScript 側でグローバルチューニングパラメータを取得
SimulationTuningParams getSimulationTuningParams() {
    return gSimulationTuning;
}

// JavaScript 側からグローバルチューニングパラメータを設定
// maxEscapeWeight は 0〜1 にクランプ
void setSimulationTuningParams(const SimulationTuningParams &params) {
    gSimulationTuning = params;
    gSimulationTuning.maxEscapeWeight = std::clamp(gSimulationTuning.maxEscapeWeight, 0.0f, 1.0f);
    gSimulationTuning.schoolPullCoefficient = std::max(gSimulationTuning.schoolPullCoefficient, 0.0f);
    gSimulationTuning.schoolPullStartDistance =
      std::max(gSimulationTuning.schoolPullStartDistance, 0.0f);
    gSimulationTuning.schoolPullFullDistance = std::max(
      gSimulationTuning.schoolPullFullDistance,
      gSimulationTuning.schoolPullStartDistance + 1e-3f);
    gSimulationTuning.schoolPullDenseScale =
      std::clamp(gSimulationTuning.schoolPullDenseScale, 0.0f, 1.0f);
    gSimulationTuning.interactionStepFrames =
      std::clamp(gSimulationTuning.interactionStepFrames, 1, 4);

    gSimulationTuning.alarmRelay = std::clamp(gSimulationTuning.alarmRelay, 0.0f, 0.95f);
    gSimulationTuning.startleInterval = std::max(gSimulationTuning.startleInterval, 0.0f);
    gSimulationTuning.escapeSpeedScale = std::max(gSimulationTuning.escapeSpeedScale, 1.0f);
    gSimulationTuning.currentStrength = std::max(gSimulationTuning.currentStrength, 0.0f);

    // ソフト境界は「無効化しやすさ」と「破綻防止」を優先してクランプ。
    gSimulationTuning.softBoundaryRadius = std::max(gSimulationTuning.softBoundaryRadius, 0.0f);
    gSimulationTuning.softBoundaryStart = std::max(gSimulationTuning.softBoundaryStart, 0.0f);
    if (gSimulationTuning.softBoundaryRadius > 0.0f) {
      gSimulationTuning.softBoundaryStart =
        std::min(gSimulationTuning.softBoundaryStart, gSimulationTuning.softBoundaryRadius);
    }
    gSimulationTuning.softBoundarySteer = std::max(gSimulationTuning.softBoundarySteer, 0.0f);
}

void configureGroundPlaneFromJS(bool enabled, float height, float blendDistance,
                                float stiffness, float damping) {
    BoidSimulation::instance().configureGroundPlane(
      enabled, height, blendDistance, stiffness, damping);
}

uintptr_t resizeSteeringGuideInput(int count) {
    if (count < 0) {
      return 0;
    }
    return reinterpret_cast<uintptr_t>(
      BoidSimulation::instance().getSteeringEnvironment().resizeGuideInput(
        static_cast<std::size_t>(count)));
}

bool commitSteeringGuideInput(int count) {
    return count >= 0 &&
      BoidSimulation::instance().getSteeringEnvironment().commitGuideInput(
        static_cast<std::size_t>(count));
}

uintptr_t resizeSteeringObstacleInput(int count) {
    if (count < 0) {
      return 0;
    }
    return reinterpret_cast<uintptr_t>(
      BoidSimulation::instance().getSteeringEnvironment().resizeObstacleInput(
        static_cast<std::size_t>(count)));
}

bool commitSteeringObstacleInput(int count) {
    return count >= 0 &&
      BoidSimulation::instance().getSteeringEnvironment().commitObstacleInput(
        static_cast<std::size_t>(count));
}

EMSCRIPTEN_BINDINGS(my_module)
{
    value_object<glm::vec3>("Vec3")
        .field("x", &glm::vec3::x)
        .field("y", &glm::vec3::y)
        .field("z", &glm::vec3::z);

value_object<SpeciesParams>("SpeciesParams")
    .field("species", &SpeciesParams::species)
    .field("count", &SpeciesParams::count)
    .field("cohesion", &SpeciesParams::cohesion)
    .field("separation", &SpeciesParams::separation)
    .field("alignment", &SpeciesParams::alignment)
    .field("maxSpeed", &SpeciesParams::maxSpeed)
    .field("minSpeed", &SpeciesParams::minSpeed)
    .field("maxTurnAngle", &SpeciesParams::maxTurnAngle)
    .field("separationRange", &SpeciesParams::separationRange)
    .field("alignmentRange", &SpeciesParams::alignmentRange)
    .field("cohesionRange", &SpeciesParams::cohesionRange)
    .field("maxNeighbors", &SpeciesParams::maxNeighbors)
    .field("lambda", &SpeciesParams::lambda)
    .field("tau", &SpeciesParams::tau)
    .field("horizontalTorque", &SpeciesParams::horizontalTorque)
    .field("bodyHeadLength", &SpeciesParams::bodyHeadLength)
    .field("bodyTailLength", &SpeciesParams::bodyTailLength)
    .field("bodyRadius", &SpeciesParams::bodyRadius)
    .field("predatorAlertRadius", &SpeciesParams::predatorAlertRadius)
    .field("isPredator", &SpeciesParams::isPredator)
    .field("schoolPullEnabled", &SpeciesParams::schoolPullEnabled);

value_object<SimulationTuningParams>("SimulationTuningParams")
    .field("threatDecay", &SimulationTuningParams::threatDecay)
    .field("maxEscapeWeight", &SimulationTuningParams::maxEscapeWeight)
    .field("baseEscapeStrength", &SimulationTuningParams::baseEscapeStrength)
    .field("schoolPullCoefficient", &SimulationTuningParams::schoolPullCoefficient)
    .field("schoolPullStartDistance", &SimulationTuningParams::schoolPullStartDistance)
    .field("schoolPullFullDistance", &SimulationTuningParams::schoolPullFullDistance)
    .field("schoolPullDenseScale", &SimulationTuningParams::schoolPullDenseScale)
    .field("interactionStepFrames", &SimulationTuningParams::interactionStepFrames)
    .field("alarmRelay", &SimulationTuningParams::alarmRelay)
    .field("startleInterval", &SimulationTuningParams::startleInterval)
    .field("escapeSpeedScale", &SimulationTuningParams::escapeSpeedScale)
    .field("currentStrength", &SimulationTuningParams::currentStrength)
    .field("softBoundaryRadius", &SimulationTuningParams::softBoundaryRadius)
    .field("softBoundaryStart", &SimulationTuningParams::softBoundaryStart)
    .field("softBoundarySteer", &SimulationTuningParams::softBoundarySteer);

    class_<Boid>("Boid")
        .constructor<>()
        .property("position", &Boid::position)
        .property("velocity", &Boid::velocity)
        .property("acceleration", &Boid::acceleration)
        .property("id", &Boid::id)
        .property("stress", &Boid::stress)
        .property("speciesId", &Boid::speciesId);

    class_<BoidSimulation>("BoidSimulation")
        .constructor<>()
        .function("build", &BoidSimulation::build)
        .function("update", &BoidSimulation::update)
        .function("updateFixedStep", &BoidSimulation::updateFixedStep)
        .function("setFlockSize", &BoidSimulation::setFlockSize)
        .function("getPositionsPtr", &BoidSimulation::getPositionsPtr)
        .function("getVelocitiesPtr", &BoidSimulation::getVelocitiesPtr)
        .function("getBoidCount", &BoidSimulation::getBoidCount)
        .function("initializeBoids", &BoidSimulation::initializeBoids)
        .function("getGlobalSpeciesParams", &BoidSimulation::getGlobalSpeciesParams)
        .function("setGlobalSpeciesParams", &BoidSimulation::setGlobalSpeciesParams)
        .function("getRoot", &BoidSimulation::getRoot, allow_raw_pointers())
        .function("setRandomSeed", &BoidSimulation::setRandomSeed)
        .function("getRandomSeed", &BoidSimulation::getRandomSeed)
        .function("setFixedTimeStep", &BoidSimulation::setFixedTimeStep)
        .function("getFixedTimeStep", &BoidSimulation::getFixedTimeStep);

    class_<BoidUnit>("BoidUnit")
        .property("center", &BoidUnit::center)
        .property("radius", &BoidUnit::radius)
        .property("children", &BoidUnit::children, allow_raw_pointers());

    register_vector<Boid>("VectorBoid");
    register_vector<BoidUnit *>("VectorBoidUnit");
    register_vector<SpeciesParams>("VectorSpeciesParams");

    function("setGlobalSpeciesParamsFromJS", &setGlobalSpeciesParamsFromJS);
    function("getSimulationTuningParams", &getSimulationTuningParams);
    function("setSimulationTuningParams", &setSimulationTuningParams);
    function("callInitBoids", &callInitBoids); // 新しい関数を登録
    function("configureGroundPlane", &configureGroundPlaneFromJS);
    function("resizeSteeringGuideInput", &resizeSteeringGuideInput);
    function("commitSteeringGuideInput", &commitSteeringGuideInput);
    function("resizeSteeringObstacleInput", &resizeSteeringObstacleInput);
    function("commitSteeringObstacleInput", &commitSteeringObstacleInput);
}

