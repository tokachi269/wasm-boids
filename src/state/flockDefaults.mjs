// App.vue と scripts/evaluate-behavior.mjs が共有する群れの既定値。

// 捕食者は常に大型魚のモデルで描く。
export function isLargeModel(species) {
  return Boolean(species.isPredator) || species.model === "large";
}

// 体長がイワシの何倍か。bodyScale はモデルへの倍率で、大型魚のモデルは元から2.5倍ある。
export function relativeBodyLength(species) {
  return (species.bodyScale ?? 1) * (isLargeModel(species) ? 2.5 : 1);
}

// 重なりを避けるための体の寸法。
export function bodyLengths(species) {
  const length = relativeBodyLength(species);
  return {
    bodyHeadLength: -0.15 * length,
    bodyTailLength: 0.33 * length,
    bodyRadius: 0.035 * length,
  };
}

// 最初の種が主役。model は "sardine" か "large"、bodyTint は模様へ掛ける色。
const SIDE_SCHOOL = {
  cohesion: 0.5,
  cohesionRange: 4,
  separation: 2,
  alignment: 12,
  alignmentRange: 1,
  maxTurnAngle: 0.35,
  maxNeighbors: 4,
  horizontalTorque: 0.026,
  lambda: 0.4,
  tau: 0.4,
  predatorAlertRadius: 2,
  schoolCohesion: 6,
  isPredator: false,
  model: "sardine",
  bodyTint: "#ffffff",
};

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
    schoolCohesion: 2, // 群れの端にいる魚が内側へ向く強さ
    isPredator: false,
    speciesId: 0,
    model: "sardine",
    bodyScale: 1,
    bodyTint: "#ffffff",
  },
  {
    ...SIDE_SCHOOL,
    species: "アジ",
    count: 400,
    separationRange: 0.4,
    maxSpeed: 0.45,
    speciesId: 1,
    bodyScale: 1.5,
    bodyTint: "#ffe9b0",
  },
  {
    ...SIDE_SCHOOL,
    species: "キビナゴ",
    count: 1500,
    separationRange: 0.16,
    maxSpeed: 0.3,
    speciesId: 2,
    bodyScale: 0.55,
    bodyTint: "#b8d4ff",
  },
  {
    ...SIDE_SCHOOL,
    species: "カンパチ",
    count: 18,
    cohesionRange: 5,
    separationRange: 1,
    alignment: 6,
    alignmentRange: 3,
    maxSpeed: 0.55,
    maxTurnAngle: 0.2,
    predatorAlertRadius: 0, // 捕食者を恐れない大きさ
    schoolCohesion: 3,
    speciesId: 3,
    model: "large",
    bodyScale: 0.9,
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
    speciesId: 4,
    model: "large",
    bodyScale: 1,
    bodyTint: "#ffffff",
  },
];

export const DEFAULT_TUNING = {
  threatDecay: 0.25, // 脅威減衰速度（内部時計は実時間の5倍）
  maxEscapeWeight: 0.7, // 逃避方向の最大割合（0〜1）
  baseEscapeStrength: 4.0, // 逃避舵取り強度（目標速度へ寄せる強さ）
  schoolSightRange: 23, // はぐれた魚が仲間を見つけられる距離
  interactionStepFrames: 2,
  alarmRelay: 0.7, // 近傍へ伝わる警戒の割合
  startleInterval: 5, // 自発的な驚きの平均間隔（秒）
  escapeSpeedScale: 2.3, // 逃避時の速度倍率
  softBoundaryRadius: 32, // 遊泳域の外縁
  softBoundaryStart: 20, // ここから中心へ向きを変え始める
  softBoundarySteer: 8,
};

// 群れの形。動きのルールは共通で、係数だけを変える。
// 捕食者以外の全魚種へ、それぞれの既定値に対する倍率として掛ける。
const SHAPED_KEYS = [
  "cohesion",
  "separation",
  "separationRange",
  "alignment",
  "maxSpeed",
  "schoolCohesion",
];
export const SCHOOL_SHAPES = {
  school: { label: "標準", scale: {} },
  flow: { label: "流れる群れ", scale: { schoolCohesion: 0.5 } },
  ball: {
    label: "密な玉",
    scale: { separation: 1.5, alignment: 0.5, schoolCohesion: 6 },
  },
  shoal: {
    label: "ゆるい群れ",
    scale: {
      cohesion: 0.2,
      separation: 1.5,
      separationRange: 3.2,
      alignment: 0.05,
      maxSpeed: 0.57,
      schoolCohesion: 1.25,
    },
  },
};

// その魚種に掛ける係数。既定にない魚種は主役の値を基準にする。
export function shapedParams(species, shape) {
  if (species.isPredator) return {};
  const base =
    DEFAULT_SPECIES.find((entry) => entry.species === species.species) ??
    DEFAULT_SPECIES[0];
  return Object.fromEntries(
    SHAPED_KEYS.map((key) => [
      key,
      Number((base[key] * (shape.scale[key] ?? 1)).toPrecision(3)),
    ]),
  );
}
