// App.vue と scripts/evaluate-behavior.mjs が共有する群れの既定値。
export const DEFAULT_SPECIES = [
  {
    species: "Boids", // 種族名
    count: 20000, // 群れの数（低スペック端末では App.vue が減らす）
    // 画面ガワの初期値（画像の値）
    cohesion: 0.5, // 凝集
    cohesionRange: 4, // 凝集範囲
    separation: 2, // 分離
    separationRange: 0.25, // 分離範囲
    alignment: 12, // 整列
    alignmentRange: 1, // 整列範囲
    maxSpeed: 0.35, // 最大速度
    maxTurnAngle: 0.35, // 旋回角速度の上限（速さに依存しない）
    maxNeighbors: 4, // 最大近傍数
    horizontalTorque: 0.026, // 水平化トルク
    lambda: 0.4, // 巡航速度へ戻る速さ
    tau: 0.4, // 記憶時間
    predatorAlertRadius: 2.0, // 捕食者を察知して逃避を始める距離
    schoolCohesion: 6, // 群れの端にいる魚が内側へ向く強さ
    isPredator: false,
  },
  {
    species: "Predator",
    count: 2,
    cohesion: 0.0, // 捕食者は群集力学を使わない
    cohesionRange: 5.5,
    separation: 0.0,
    separationRange: 0.1,
    alignment: 0.0,
    alignmentRange: 1.0,
    predatorAlertRadius: 0.0,
    maxSpeed: 1.5,
    minSpeed: 1.2,
    maxTurnAngle: 0.5,
    maxNeighbors: 0,
    lambda: 0.6,
    tau: 1.0, // 捕食者は常に追いかける
    horizontalTorque: 0.01,
    schoolCohesion: 0,
    isPredator: true, // 捕食者フラグ
  },
];

export const DEFAULT_TUNING = {
  threatDecay: 0.25, // 脅威減衰速度（内部時計は実時間の5倍）
  maxEscapeWeight: 0.7, // 逃避方向の最大割合（0〜1）
  baseEscapeStrength: 4.0, // 逃避舵取り強度（目標速度へ寄せる強さ）
  schoolSightRange: 22, // 仲間のまとまりが見える距離
  interactionStepFrames: 2,
  alarmRelay: 0.7, // 近傍へ伝わる警戒の割合
  startleInterval: 5, // 自発的な驚きの平均間隔（秒）
  escapeSpeedScale: 2.3, // 逃避時の速度倍率
  currentStrength: 0.6, // 群れの形を変える潮の強さ
  softBoundaryRadius: 20, // 遊泳域の外縁
  softBoundaryStart: 10, // ここから中心へ向きを変え始める
  softBoundarySteer: 8,
};

// 群れの形。動きのルールは共通で、係数だけを変える。
// species は通常魚へ、tuning は全体へ上書きする。
const FLOW_SPECIES = {
  cohesion: 0.5,
  separation: 2,
  separationRange: 0.25,
  alignment: 12,
  maxSpeed: 0.35,
  schoolCohesion: 6,
};
const NEAR_CENTER = { schoolSightRange: 14, softBoundaryStart: 6, softBoundaryRadius: 14 };
export const SCHOOL_SHAPES = {
  flow: { label: "流れる群れ", species: FLOW_SPECIES, tuning: {
    currentStrength: 0.6, schoolSightRange: 22, softBoundaryStart: 10, softBoundaryRadius: 20,
  } },
  mill: {
    label: "渦",
    species: { ...FLOW_SPECIES, maxSpeed: 0.6, schoolCohesion: 5 },
    tuning: { ...NEAR_CENTER, currentStrength: 0.6 },
  },
  ball: {
    label: "密な玉",
    species: { ...FLOW_SPECIES, separation: 3, alignment: 6, schoolCohesion: 12 },
    tuning: { ...NEAR_CENTER, currentStrength: 0.2 },
  },
  shoal: {
    label: "ゆるい群れ",
    species: {
      ...FLOW_SPECIES,
      cohesion: 0.1,
      separation: 3,
      separationRange: 0.8,
      alignment: 0.6,
      maxSpeed: 0.2,
      schoolCohesion: 2.5,
    },
    tuning: { ...NEAR_CENTER, currentStrength: 0.3 },
  },
};
