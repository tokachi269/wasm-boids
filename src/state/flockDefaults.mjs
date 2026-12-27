// App.vue と scripts/evaluate-behavior.mjs が共有する群れの既定値。

// 魚のモデル。public/models/<キー>.glb に対応し、どれもイワシと同じ全長で作ってある。
export const FISH_MODELS = {
  sardine: "イワシ",
  aji: "アジ",
  saba: "サバ",
  kamasu: "カマス",
  isaki: "イサキ",
  katsuo: "カツオ",
  madai: "マダイ",
  kanpachi: "カンパチ",
  buri: "ブリ",
};

export function fishModelOf(species) {
  return species.model in FISH_MODELS ? species.model : "sardine";
}

// 重なりを避けるための体の寸法。
export function bodyLengths(species) {
  const length = species.bodyScale ?? 1; // イワシを1とした体長
  return {
    bodyHeadLength: -0.15 * length,
    bodyTailLength: 0.33 * length,
    bodyRadius: 0.035 * length,
  };
}

// 最初の種が主役。bodyTint は模様へ掛ける色。
// 巡航の速さと仲間との間隔は、体長を単位にして種ごとに変える（maxSpeed × 約4.3 が実時間の速さ）。
const SIDE_SCHOOL = {
  cohesion: 0.5,
  cohesionRange: 4,
  separation: 2,
  alignment: 0.7, // 強すぎると全員が平行にそろい、群れがまっすぐ進むだけになる
  alignmentRange: 1,
  maxTurnAngle: 0.35,
  maxNeighbors: 4,
  torqueStrength: 3,
  horizontalTorque: 0.026,
  lambda: 1,
  tau: 0.4,
  predatorAlertRadius: 2,
  schoolCohesion: 6,
  wander: 0.1,
  glide: 0.25,
  isPredator: false,
  bodyTint: "#ffffff",
};

export const DEFAULT_SPECIES = [
  {
    species: "Boids", // 種族名
    count: 20000, // 群れの数（低スペック端末では App.vue が減らす）
    // 画面ガワの初期値（画像の値）
    cohesion: 0.5, // 凝集
    cohesionRange: 4, // 凝集範囲
    separation: 1, // 分離
    separationRange: 0.25, // 分離範囲
    alignment: 12, // 整列
    alignmentRange: 1, // 整列範囲
    maxSpeed: 0.35, // 最大速度
    maxTurnAngle: 0.35, // 旋回角速度の上限（速さに依存しない）
    maxNeighbors: 4, // 最大近傍数
    torqueStrength: 3, // 回転トルク。小さいほど旋回が尾を引く
    horizontalTorque: 0.026, // 水平化トルク
    lambda: 0.54, // 巡航速度へ戻る速さ
    tau: 0.4, // 記憶時間
    predatorAlertRadius: 2.5, // 捕食者を察知して逃避を始める距離
    schoolCohesion: 3, // 群れの端にいる魚が内側へ向く強さ
    schoolSize: 100000, // 周りにこの数の仲間が見えれば、それ以上は集まろうとしない
    wander: 0, // 自分から向きを変えるゆらぎの大きさ
    glide: 0.2, // 尾を振って加速し、惰性で進む緩急の幅
    swimRange: 0.2, // 主役なので全体の重心を遊泳域の中央に留め、ほかの種がその周りを泳ぐ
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
    separationRange: 0.5,
    maxSpeed: 0.35,
    schoolSize: 120,
    speciesId: 1,
    model: "aji",
    bodyScale: 1.4,
    alignment: 1.5,
    wander: 0.08,
  },
  {
    ...SIDE_SCHOOL,
    species: "サバ",
    count: 300,
    separationRange: 0.55,
    maxSpeed: 0.61,
    schoolSize: 200,
    speciesId: 2,
    model: "saba",
    bodyScale: 1.7,
    glide: 0.1,
    alignment: 2,
    wander: 0.07,
  },
  {
    ...SIDE_SCHOOL,
    species: "カマス",
    count: 120,
    separationRange: 0.5,
    maxSpeed: 0.25,
    schoolSize: 60,
    speciesId: 3,
    model: "kamasu",
    bodyScale: 1.7,
    glide: 0.3,
    alignment: 1.5,
    wander: 0.08,
  },
  {
    ...SIDE_SCHOOL,
    species: "イサキ",
    count: 120,
    separationRange: 1.1,
    maxSpeed: 0.22,
    schoolSize: 30,
    alignment: 0.6,
    speciesId: 4,
    model: "isaki",
    bodyScale: 1.6,
    wander: 0.13,
    glide: 0.3,
  },
  {
    ...SIDE_SCHOOL,
    species: "カツオ",
    count: 40,
    separationRange: 1.4,
    maxSpeed: 0.92,
    schoolSize: 15,
    alignmentRange: 2,
    maxTurnAngle: 0.25,
    predatorAlertRadius: 0, // 捕食者を恐れない大きさ
    speciesId: 5,
    model: "katsuo",
    bodyScale: 2.3,
    glide: 0, // 休まず泳ぎ続ける
    alignment: 2,
    wander: 0.07,
  },
  {
    ...SIDE_SCHOOL,
    species: "マダイ",
    count: 12,
    separationRange: 1.2,
    maxSpeed: 0.2,
    schoolSize: 1,
    alignment: 0.2, // 群れずに、ほぼ単独で泳ぐ
    maxTurnAngle: 0.25,
    predatorAlertRadius: 0,
    speciesId: 6,
    model: "madai",
    bodyScale: 2.1,
    wander: 0.14,
    glide: 0.35,
  },
  {
    ...SIDE_SCHOOL,
    species: "カンパチ",
    count: 18,
    separationRange: 1.8,
    maxSpeed: 0.5,
    schoolSize: 6,
    cohesionRange: 5,
    alignment: 1.2,
    alignmentRange: 3,
    maxTurnAngle: 0.2,
    predatorAlertRadius: 0,
    schoolCohesion: 3,
    speciesId: 7,
    model: "kanpachi",
    bodyScale: 2.3,
    glide: 0.12,
    wander: 0.08,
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
    torqueStrength: 6,
    horizontalTorque: 0.01,
    schoolCohesion: 0,
    schoolSize: 1,
    wander: 0,
    glide: 0,
    isPredator: true, // 捕食者フラグ
    speciesId: 8,
    model: "buri",
    bodyScale: 2.6,
    bodyTint: "#ffffff",
  },
];

export const DEFAULT_TUNING = {
  threatDecay: 0.1, // 脅威減衰速度（内部時計は実時間の5倍）
  maxEscapeWeight: 0.7, // 逃避方向の最大割合（0〜1）
  baseEscapeStrength: 8, // 逃避舵取り強度（目標速度へ寄せる強さ）
  schoolSightRange: 23, // はぐれた魚が仲間を見つけられる距離
  interactionStepFrames: 2,
  alarmRelay: 0.75, // 近傍へ伝わる警戒の割合
  startleInterval: 5, // 自発的な驚きの平均間隔（秒）
  escapeSpeedScale: 1.8, // 逃避時の速度倍率
  softBoundaryRadius: 32, // 遊泳域の外縁
  softBoundaryStart: 20, // ここから中心へ向きを変え始める
  softBoundarySteer: 6,
};
