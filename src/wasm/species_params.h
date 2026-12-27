#pragma once
#include <string>

struct SpeciesParams {
  std::string species;
  int count = 100; // 個体数
  int speciesId = 1; // 種の識別子
  float cohesion = 0.01f;
  float separation = 0.1f;
  float alignment = 0.05f;
  float maxSpeed = 1.0f;
  float minSpeed = 0.1f;
  // 旋回角速度の上限 (rad/sim sec)。速さには依存しない。
  float maxTurnAngle = 0.01f;
  float separationRange = 10.0f;
  float alignmentRange = 30.0f;
  float cohesionRange = 50.0f;
  int maxNeighbors = 4;
  float lambda = 0.4f; // 巡航速度へ戻る速さ (1/sim sec)
  float tau = 0.2f;
  float horizontalTorque = 0.005f;
  // 旋回の慣性。目標の角速度へ近づく速さ (1/sim sec)。小さいほど向きの変化が尾を引く。
  float torqueStrength = 3.0f;
  float velocityEpsilon = 0.0001f;
  float fieldOfViewDeg = 300.0f; // 後方の死角だけを除く
  float bodyHeadLength = -0.15f; // 先端までの距離（正負は魚のローカル前方基準）
  float bodyTailLength = 0.33f; // 後端までの距離
  float bodyRadius = 0.035f;    // 直径0.07mの半径
  float predatorAlertRadius = 1.0f; // 捕食者を察知して逃避を始める距離（種ごとに設定可能）
  float schoolCohesion = 0.0f; // 群れの端にいる魚が内側へ向く強さ
  // 周りにこの数の仲間が見えれば、それ以上は集まろうとしない。小さいほど小さな群れに分かれる。
  float schoolSize = 100000.0f;
  // 自分から向きを変えるゆらぎの大きさ。旋回角速度の標準偏差 (rad/sim sec)。
  float wander = 0.0f;
  // 尾を振って加速し、惰性で進む緩急の幅。巡航の速さに対する割合で、0なら休まず尾を振る。
  float glide = 0.0f;
  // 遊泳域のうち泳ぎ回る広さ (0.1〜1)。小さい種ほど、全体の重心が中央に留まる。
  float swimRange = 1.0f;
  bool isPredator = false; // この種が捕食者かどうか
};
