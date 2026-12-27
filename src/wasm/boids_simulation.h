#pragma once
#include <stack>
#include <mutex>
#include <vector>
#include <array>
#include <cstdint>
#include <atomic>
#include <random>
#include <span>
#include "boid_unit.h"
#include "boid.h"
#include "species_params.h"
#include "boids_buffers.h"
#include "spatial_index.h"
#include "boid_tree_spatial_index.h"
#include "steering_environment.h"
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
#include "interaction_diagnostics.h"
#endif

// 群れシミュレーションの世界状態（更新ループ・SoAバッファ・デバッグ集計）を保持する。
// かつては BoidUnit ツリー実装まで抱えていたため BoidTree と呼んでいたが、
// SpatialIndex 実装を分離したことで実態は「シミュレーション本体」なので改名する。
class BoidSimulation : public SpatialIndex
{
public:
    enum class Phase : int {
        UpdateRecursive = 0,
        TreeTraversal,
        ComputeBoidInteraction,
        Predator,
        Kinematics,
        Build,
        Reorder,
        ClusterUpdate,
        SplitMerge,
        Count
    };
    static constexpr int kPhaseCount = static_cast<int>(Phase::Count);
    static constexpr int kParallelPhaseCount = 2;
    static constexpr int kLocalityKindCount = 3;
    static constexpr int kBehaviorInspectorFloatCount = 27;

    struct PhaseTimings {
        double ms[kPhaseCount]{};
        long calls[kPhaseCount]{};
    };

    struct ParallelTimings {
        double taskMs[kParallelPhaseCount]{};
        double maxTaskMs[kParallelPhaseCount]{};
        double minTaskMs[kParallelPhaseCount]{};
        double worstMaxOverMean[kParallelPhaseCount]{};
        long tasks[kParallelPhaseCount]{};
        long frames[kParallelPhaseCount]{};
    };

    struct LocalityStats {
        uint64_t buckets[kLocalityKindCount][6]{};
        uint64_t distanceSum[kLocalityKindCount]{};
        uint64_t samples[kLocalityKindCount]{};
    };

    static BoidSimulation& instance();
    static BoidSimulation& defaultInstance();
    struct LeafCacheEntry {
        BoidUnit *node;
        BoidUnit *parent;
    };

    struct SpeciesEnvelope {
        glm::vec3 center = glm::vec3(0.0f);
        float radius = 0.0f;
        float count = 0.0f;
    };
    struct SpeciesCluster {
        glm::vec3 center = glm::vec3(0.0f);
        glm::vec3 avgVelocity = glm::vec3(0.0f);
        glm::vec3 frameSumPosition = glm::vec3(0.0f);
        // 分散(広がり)推定用に二乗和も保持する。
        // E[x^2] - (E[x])^2 から RMS 半径を計算でき、中心が多少ズレても安定する。
        glm::vec3 frameSumPositionSq = glm::vec3(0.0f);
        // leaf 単位で集計すると中心だけでは内部の広がりが落ちるため、
        // leaf 半径も加算して「塊の実寸」を過小評価しにくくする。
        float frameSumLeafRadius = 0.0f;
        glm::vec3 frameSumVelocity = glm::vec3(0.0f);
        float radius = 1.0f;
        float weight = 0.0f;
        int frameContributionCount = 0;
        float lastUpdateTimeSeconds = -1024.0f;
        bool active = false;
    };

    // 小クラスター（speciesClusters）から更に上位の「群れ（大クラスター）」を推定する。
    // - “密集している小クラスター群”を連結成分としてまとめる
    // - 中心が毎フレーム飛ばないように、10秒スケールのEMAで追跡する
    // 1要素は 1つの群れ（大クラスター）を表す。
    struct SpeciesSchoolCluster {
        glm::vec3 center = glm::vec3(0.0f);
        glm::vec3 avgVelocity = glm::vec3(0.0f);
        float radius = 1.0f;
        float weight = 0.0f;
        float trackingConfidence = 0.0f;
        float lastUpdateTimeSeconds = -1024.0f;
        bool active = false;
    };
    
    BoidSimulation();
    ~BoidSimulation();

    // ---- 参照専用の軽量アクセサ（外部からの直アクセスを減らす） ----
    BoidUnit *getRoot() const { return root; }
    int getFrameCount() const { return frameCount; }
    uint64_t getInteractionUpdateCount() const {
        return interactionUpdateCount_;
    }
    float getSimulationTimeSeconds() const { return simulationTimeSeconds_; }
    int getMaxBoidsPerUnit() const { return maxBoidsPerUnit; }
    void setMaxBoidsPerUnit(int value) { maxBoidsPerUnit = value; }
    const SoABuffers& getBuffers() const { return buf; }
    SoABuffers& getBuffersMutable() { return buf; }
    const std::vector<SpeciesParams>& getSpeciesParamsList() const { return speciesParams_; }
    void setRandomSeed(uint32_t seed);
    uint32_t getRandomSeed() const { return randomSeed_; }
    void setFixedTimeStep(float dt);
    float getFixedTimeStep() const { return fixedTimeStep_; }
    SteeringEnvironment &getSteeringEnvironment() { return steeringEnvironment_; }
    const SteeringEnvironment &getSteeringEnvironment() const {
        return steeringEnvironment_;
    }
    void setGuides(const std::vector<boids::Guide> &guides) {
        steeringEnvironment_.setGuides(guides);
    }
    void setObstacles(const std::vector<boids::Obstacle> &obstacles) {
        steeringEnvironment_.setObstacles(obstacles);
    }
    void configureGroundPlane(bool enabled, float height,
                              float influenceDistance, float strength,
                              float damping) {
        steeringEnvironment_.configureGroundPlane(
            enabled, height, influenceDistance, strength, damping);
    }
    void setSpatialReorderCadence(int frames) {
        spatialReorderCadence_ = frames > 0 ? frames : 0;
    }
    int getSpatialReorderCadence() const { return spatialReorderCadence_; }
    void setReorderValidationEnabled(bool enabled) {
        reorderValidationEnabled_ = enabled;
        reorderValidationFailures_ = 0;
    }
    int getReorderValidationFailures() const { return reorderValidationFailures_; }
    PhaseTimings getPhaseTimings() const { return phaseTimings_; }
    ParallelTimings getParallelTimings() const { return parallelTimings_; }
    void resetPhaseTimings();
    void recordPhaseTiming(Phase phase, double milliseconds, long calls = 1);
    void recordParallelTimings(int phase, const double *milliseconds,
                               std::size_t count);
    void setParallelTimingEnabled(bool enabled) { parallelTimingEnabled_ = enabled; }
    bool isParallelTimingEnabled() const { return parallelTimingEnabled_; }
    void beginLocalitySample();
    void endLocalitySample() { localitySamplingEnabled_.store(false); }
    bool isLocalitySamplingEnabled() const {
        return localitySamplingEnabled_.load(std::memory_order_relaxed);
    }
    LocalityStats getLocalityStats() const;
    void recordNeighborIndexDistance(int kind, int selfIndex,
                                     int neighborIndex);
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
    InteractionDiagnostics getInteractionDiagnostics() const;
    void mergeInteractionDiagnostics(const InteractionDiagnostics &diagnostics);
#endif

    // 選択した1個体だけを対象にする読み取り専用の挙動診断。
    // -1 で無効。通常実行時は記録処理を行わない。
    void setBehaviorInspectorIndex(int index);
    int getBehaviorInspectorIndex() const { return behaviorInspectorIndex_; }
    bool isBehaviorInspectorTarget(int index) const {
        return behaviorInspectorIndex_ >= 0 && behaviorInspectorIndex_ == index;
    }
    void recordBehaviorInteraction(int index, const glm::vec3 &separation,
                                   const glm::vec3 &alignment,
                                   const glm::vec3 &cohesion,
                                   const glm::vec3 &schoolPull,
                                   int neighborCount, float schoolDistance,
                                   float schoolInfluenceScale);
    void recordBehaviorDesiredMotion(int index, const glm::vec3 &desiredDirection,
                                     float desiredSpeed);
    void recordBehaviorTurnLimited(int index);
    void recordBehaviorFinalMotion(int index, const glm::vec3 &actualDirection,
                                   float finalSpeed, bool speedClamped);
    uintptr_t getBehaviorInspectorPtr();
    int getBehaviorInspectorCount() const {
        return behaviorInspectorIndex_ >= 0 ? kBehaviorInspectorFloatCount : 0;
    }

    // 空間インデックス（現状は BoidUnit ツリー）を保持値で再構築する。
    void rebuildSpatialIndex() { build(); }

    // JS 側の色分け等に使う speciesIds 配列。
    uintptr_t getSpeciesIdsPtr() const {
        const auto &ids = buf.speciesIds;
        return ids.empty() ? 0 : reinterpret_cast<uintptr_t>(ids.data());
    }
    uintptr_t getStableIdsPtr() const {
        return buf.ids.empty() ? 0 : reinterpret_cast<uintptr_t>(buf.ids.data());
    }

    // SoA ダブルバッファの読み取り側→書き込み側を同期する（デバッグ/可視化用途）。
    void syncWriteFromReadBuffers() { buf.syncWriteFromRead(); }
    
    void setFlockSize(int newSize, float posRange, float velRange);
    void initializeBoids(const std::vector<SpeciesParams> &speciesParamsList, float posRange, float velRange);
    // 空間インデックスを再構築する（maxBoidsPerUnit を使用）。
    void build();
    void update(float dt = 1.0f);
    void updateFixedStep(float simulationDt, float realDt);
    // バッファ更新
    uintptr_t getPositionsPtr();
    uintptr_t getVelocitiesPtr();
    uintptr_t getOrientationsPtr();
    int getBoidCount() const;
    std::unordered_map<int, int> collectBoidUnitMapping();
    void setUnitSimpleDensity(int unitId, float value);
    uintptr_t getUnitSimpleDensityPtr();
    int getUnitSimpleDensityCount() const;
    bool isUnitSimpleDensityRequested() const;
    const std::vector<SpeciesCluster> *getSpeciesClusters(int speciesId) const;
    const std::vector<SpeciesSchoolCluster> *getSpeciesSchoolClusters(int speciesId) const;
    uintptr_t getSpeciesEnvelopePtr();
    int getSpeciesEnvelopeCount() const;

    // Species cluster debug export
    uintptr_t getSpeciesClustersPtr();
    int getSpeciesClustersCount() const;

    // Species school clusters debug export
    uintptr_t getSpeciesSchoolClustersPtr();
    int getSpeciesSchoolClustersCount() const;
    SpeciesParams getGlobalSpeciesParams(std::string species);
    void setGlobalSpeciesParams(const SpeciesParams &params);

    /**
     * 捕食者影響（警戒距離）の上限を返す。
     * - 捕食者の探索/警戒は「全非捕食者の predatorAlertRadius の最大値」を使う。
     * - これを毎回スキャンすると非常に重いので、setGlobalSpeciesParams() でキャッシュする。
     */
    float getMaxPredatorAlertRadius() const { return maxPredatorAlertRadius_; }

    // SpatialIndex implementation
    void forEachGroup(const GroupVisitor &visitor) const override;
    void forEachCandidateIntersectingSphere(
        const glm::vec3 &center, float radius,
        const CandidateVisitor &visitor) const override;

    /**
     * 球交差クエリ（早期終了対応版）。
     *
     * - 外部近傍補完など「必要数が集まれば十分」な用途では、
     *   全葉を走査し続けるのは無駄になりやすい。
     * - visitor が false を返した時点で探索を打ち切る。
     *
     * 注意:
     * - BoidSimulation 固有の高速パスとして提供する。
     */
    template <typename CancelableVisitor>
    void forEachCandidateIntersectingSphereCancelable(
        const glm::vec3 &center, float radius,
        CancelableVisitor &&visitor) const {
        // BoidUnit ツリーが有効な場合は tree 実装の cancelable を使う。
        // 将来的に別の SpatialIndex 実装へ差し替えた場合は、最後まで走査するフォールバックになる。
        if (activeSpatialIndex_ == &treeSpatialIndex_) {
            treeSpatialIndex_.forEachCandidateIntersectingSphereCancelable(center, radius,
                std::forward<CancelableVisitor>(visitor));
            return;
        }

        // フォールバック: cancelできない場合は最後まで走査する。
        bool active = true;
        forEachCandidateIntersectingSphere(
            center, radius, [&](int boidIndex, int groupId) {
                if (active) {
                    active = visitor(boidIndex, groupId);
                }
            });
    }

private:
    // ---- 内部実装（外部から呼ばれないので private に寄せる） ----
    BoidUnit *root = nullptr;
    int frameCount = 0;
    std::vector<LeafCacheEntry> leafCache;
    int splitIndex = 0;
    int mergeIndex = 0;
    int maxBoidsPerUnit = 32;
    SoABuffers buf; // 中央バッファに一本化
    SoABuffers reorderScratch_;
    std::vector<SpeciesParams> speciesParams_;
    SteeringEnvironment steeringEnvironment_;
    uint32_t randomSeed_ = 5489u;
    float fixedTimeStep_ = 1.0f / 60.0f;
    int spatialReorderCadence_ = 30;
    bool reorderValidationEnabled_ = false;
    int reorderValidationFailures_ = 0;
    std::vector<int> reorderOldToNew_;
    std::vector<int> reorderNewToOld_;
    std::vector<std::vector<int>> reorderSpeciesOrder_;
    std::vector<int> reorderSpeciesBegin_;
    std::vector<int> reorderSpeciesCount_;
    std::mt19937 randomEngine_;
    PhaseTimings phaseTimings_{};
#ifdef BOIDS_INTERACTION_DIAGNOSTICS
    InteractionDiagnostics interactionDiagnostics_{};
    mutable std::mutex interactionDiagnosticsMutex_;
#endif
    ParallelTimings parallelTimings_{};
    bool parallelTimingEnabled_ = false;
    std::atomic<bool> localitySamplingEnabled_{false};
    std::atomic<uint64_t> localityBuckets_[kLocalityKindCount][6]{};
    std::atomic<uint64_t> localityDistanceSum_[kLocalityKindCount]{};
    std::atomic<uint64_t> localitySamples_[kLocalityKindCount]{};
    int behaviorInspectorIndex_ = -1;
    std::array<float, kBehaviorInspectorFloatCount> behaviorInspectorBuffer_{};
    std::vector<float> unitSimpleDensities;
    std::vector<SpeciesEnvelope> speciesEnvelopes;
    std::vector<std::vector<SpeciesCluster>> speciesClusters;
    std::vector<std::vector<SpeciesSchoolCluster>> speciesSchoolClusters;
    // JS 側に渡すため center.xyz + radius + count を 5 要素で詰めたフラット配列
    std::vector<float> speciesEnvelopeBuffer;

    // JS 側で「複数クラスター」をデバッグ可視化するためのフラット配列。
    // 1クラスターあたり 6 float: speciesId, center.x, center.y, center.z, radius, weight
    // - speciesId は JS 側で色分けに使う
    // - weight は「どれくらい生きているクラスターか」の目安（明度などに使える）
    std::vector<float> speciesClusterBuffer;
    bool speciesClusterBufferDirty = true;

    // JS 側で「大クラスター（群れ）」をデバッグ可視化するためのフラット配列。
    // 1クラスターあたり 6 float: speciesId, center.x, center.y, center.z, radius, weight
    // 形式を小クラスターと合わせることで、JS 側の描画ロジックを再利用しやすくする。
    std::vector<float> speciesSchoolClusterBuffer;
    bool speciesSchoolClusterBufferDirty = true;

    // BoidUnit プール
    std::stack<BoidUnit*> unitPool;
    std::mutex unitPoolMutex_;

    // 現在使用中の SpatialIndex 実装。
    // - 既定は BoidUnit ツリーを使う BoidTreeSpatialIndex。
    // - 将来的に UniformGrid/BVH などへ差し替えるための注入ポイント。
    BoidTreeSpatialIndex treeSpatialIndex_;
    const SpatialIndex *activeSpatialIndex_ = &treeSpatialIndex_;

    // 群れ状態の追従と寿命は simulation time で管理する。
    // tree 等の保守処理頻度は負荷に追従できるよう render frame 基準のままにする。
    void spreadStartle();
    // 広がっている最中の驚き。front が reach に届いたら終わる。
    struct Startle {
      int speciesId = 0;
      glm::vec3 origin{0.0f};
      glm::vec3 threat{0.0f};
      float front = 0.0f;
      float reach = 0.0f;
    };
    Startle startle_;
  std::mt19937 startleRandom_{1u}; // NOSONAR 再現性のための固定seed。秘密には使わない
  float nextStartleSeconds_ = 0.0f;
  float simulationTimeSeconds_ = 0.0f;
    float clusterUpdateDtAccumulator_ = 0.0f;
    int interactionFrameCounter_ = 0;
    uint64_t interactionUpdateCount_ = 0;
    // render フレームと独立した固定ステップ更新用の dt 蓄積。
    float simulationDtAccumulator_ = 0.0f;

    // プール管理
    BoidUnit* getUnitFromPool();
    void returnUnitToPool(BoidUnit* unit);
    void clearPool();

    void initializeBoidMemories(const std::vector<SpeciesParams> &speciesParamsList);
    bool reorderStorageByLeafOrder();
    bool validateReorderedState(const SoABuffers &before) const;
    void remapTreeIndices(BoidUnit *node, const std::vector<int> &oldToNew);
    // あとで手分けして組み立てる枝と、その上にある幹（親から子の順）。
    struct DeferredBranches {
        std::size_t branchSize = 0; // この匹数以下になったら枝として残す
        std::vector<std::pair<BoidUnit *, std::span<int>>> branches;
        std::vector<BoidUnit *> trunk;
    };
    void buildRecursive(BoidUnit *node, std::span<int> indices,
                        std::vector<int> &scratch, DeferredBranches *deferred);
    void trySplitRecursive(BoidUnit *node);
    void collectLeaves(const BoidUnit *node, std::vector<BoidUnit *> &leaves) const;

    void updateSpeciesEnvelopes();
    void updateSpeciesClusters(float dt);
    void updateSpeciesSchoolClusters(float dt);
    const SpeciesEnvelope *getSpeciesEnvelope(int speciesId) const;

    enum DebugRequestBits : uint8_t {
        kDebugRequestSpeciesEnvelopes = 1 << 0,
        kDebugRequestSpeciesClusters = 1 << 1,
        kDebugRequestSpeciesSchoolClusters = 1 << 2,
        kDebugRequestUnitSimpleDensity = 1 << 3,
    };

    // 可視化データの更新は「要求があった間だけ」有効化して、普段のコストを削る。
    uint8_t debugRequestBits_ = 0;
    int debugLastRequestFrame_ = -1000000;

    void markDebugRequest(uint8_t bits);

    void returnNodeToPool(BoidUnit* node);
    void collectLeavesForCache(BoidUnit *node, BoidUnit *parent);
    // レンダリング用ポインタを読み取りバッファに設定（描画時に使用）
    void setRenderPointersToReadBuffers();
    // レンダリング用ポインタを書き込みバッファに設定（デバッグ用）
    void setRenderPointersToWriteBuffers();

    // JavaScriptに公開するレンダリング用ポインタ（常に安定した読み取りバッファを指す）
    uintptr_t renderPositionsPtr_ = 0;
    uintptr_t renderVelocitiesPtr_ = 0;
    uintptr_t renderOrientationsPtr_ = 0;

    // speciesClusterBuffer の再構築（必要になった時だけ行う）
    void rebuildSpeciesClusterDebugBuffer();

    // speciesSchoolClusterBuffer の再構築（必要になった時だけ行う）
    void rebuildSpeciesSchoolClusterDebugBuffer();

    // 非捕食者種の predatorAlertRadius の最大値（捕食者影響範囲の上限）
    float maxPredatorAlertRadius_ = 1.0f;
};
