#pragma once

/**
 * グローバルな逃避・群れ調整パラメータ。
 * UI から動的に変更され、全 boid に共通して適用される。
 */
struct SimulationTuningParams {
  float threatDecay = 1.0f;             // 単位: 1/sec。値が大きいほど恐怖が早く薄れる
  float maxEscapeWeight = 0.6f;         // 逃走方向に割ける最大割合（0〜1）
  float baseEscapeStrength = 6.0f;      // 逃走ステアリング（目標速度への舵取り）強度の基礎値
  int interactionStepFrames = 2;

  float schoolSightRange = 23.0f;   // 仲間のまとまりが見える距離
  float alarmRelay = 0.7f;          // 近傍へ伝わる警戒の割合（0で伝播なし、1未満）
  float startleInterval = 5.0f;     // 自発的な驚きの平均間隔（実時間の秒）。0で無効
  float escapeSpeedScale = 2.3f;    // 逃避時の最高速度（巡航速度に対する倍率）
  float currentStrength = 0.6f;     // 群れの形を変える潮の強さ
  float millStrength = 8.0f;        // 見えている仲間の周りを回り込む強さ
  float migrationStrength = 4.0f;   // 群れごとに時々起こる、移動したい衝動の強さ

  // 散らばり過ぎ防止の、固定ワールド原点を基準にした「見えないソフト境界」。
  // - softBoundaryStart を超えたあたりから原点寄せが始まり、softBoundaryRadius に向けて強くなる。
  // - 反射やクランプではなく「速度の舵取り」で戻すため、境界で溜まりにくい。
  float softBoundaryRadius = 32.0f;     // ワールド単位。0以下で無効。
  float softBoundaryStart = 20.0f;      // ワールド単位。半径の内側でも散開抑制を少し早めに効かせたい場合に小さくする。
  float softBoundarySteer = 8.0f;       // steering 強度。大きいほど中心へ戻す舵取りが強い。
};

// グローバルなチューニングパラメータ実体
extern SimulationTuningParams gSimulationTuning;
