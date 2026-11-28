import * as THREE from 'three';
import { OCEAN_SUN_DIRECTION } from './OceanBackdrop.js';

/**
 * 海中の媒質。視線に沿った減衰と散乱をひとつの式で扱う。
 *
 * RGBごとの指数減衰、物体を暗くするのではなく視線へ足す散乱光、
 * 視線と太陽の角度で強まる前方散乱、そして散乱光の高さ方向の解析積分は
 * Abyssal Garden (MIT) の `fogIn` に倣う。
 * Copyright (c) 2026 Maksymilian Dendura. See licenses/abyssal-garden.txt.
 * https://github.com/Noniv/abyssal-garden/tree/a596354eff400d458bc2aeb9bdf5e0a9734b2bcf
 *
 * 無限遠の色の定義はこの式だけが持つ。天球も同じ式で塗るので、
 * Planeの端でも描画距離の外でも別の色が隣り合わず、境目は原理的に出ない。
 * 方向による明暗は `fall = σ - k·ray.y` という連続な式が決めるので、
 * 水平面にもどこにも折れ目は出ない。
 *
 * 高さの基準は y = 0（群れのいる層）で、そこから下るほど差し込む光が減る。
 * 係数は参照元のメートル系ではなく、このシーンのworld unit系で持つ。
 */
export const UNDERWATER_MEDIUM_GLSL = /* glsl */`
uniform vec3 uMediumColor;
uniform vec3 uMediumExtinction;
uniform vec3 uMediumDepthFalloff;
uniform vec3 uMediumSun;
uniform float uMediumSunGlow;

// 視線に沿って積み上がる散乱光。光は水面側から来るので、
// 見上げるほど経路が明るく、見下ろすほど暗い。
vec3 underwaterVeil(vec3 ray, float eyeY, float viewDistance) {
  // ray.y が大きいほど経路が明るく、減り方が緩くなる。
  // k が σ に近いと fall が 0 へ近づくため、下限を置いて発散を防ぐ。
  vec3 fall = max(
    uMediumExtinction - uMediumDepthFalloff * ray.y,
    uMediumExtinction * 0.03
  );
  vec3 path = (1.0 - exp(-fall * viewDistance)) / fall;
  float facing = max(dot(ray, uMediumSun), 0.0);
  float forward = facing * facing;
  return uMediumColor * uMediumExtinction
    * exp(uMediumDepthFalloff * min(eyeY, 0.0))
    * path * (1.0 + uMediumSunGlow * forward * forward);
}

// ray: world空間の正規化した視線。viewDistance: カメラから対象までの距離。
// eyeY: カメラのworld Y。
vec3 underwaterMedium(vec3 color, vec3 ray, float viewDistance, float eyeY) {
  // 対象へ届く太陽光は、その対象が沈んでいる深さだけ失われる。
  float targetY = eyeY + ray.y * viewDistance;
  vec3 sunReach = exp(uMediumDepthFalloff * min(targetY, 0.0));
  return color * sunReach * exp(-uMediumExtinction * viewDistance)
    + underwaterVeil(ray, eyeY, viewDistance);
}
`;

export function buildUnderwaterMediumDefaults() {
  return {
    // y = 0 を水平に見たときの水の色。上下の色はこの色から式が決める。
    color: new THREE.Color('#113054'),
    // world unit あたりの消散係数。赤から先に失われる。
    extinction: new THREE.Vector3(0.044, 0.026, 0.014),
    // 深さ1 unit あたり、差し込む光が失われる割合。
    // 消散係数に近いほど、見上げと見下ろしの明暗差が大きくなる。
    depthLightAttenuation: new THREE.Vector3(0.0422, 0.0247, 0.013),
    // 太陽を正面に見たときに散乱光へ上乗せする割合。
    sunGlow: 0.25,
  };
}

export function createUnderwaterMediumUniforms(config) {
  const uniforms = {
    uMediumColor: { value: new THREE.Color() },
    uMediumExtinction: { value: new THREE.Vector3() },
    uMediumDepthFalloff: { value: new THREE.Vector3() },
    uMediumSun: { value: OCEAN_SUN_DIRECTION },
    uMediumSunGlow: { value: 0 },
  };
  updateUnderwaterMediumUniforms(uniforms, config);
  return uniforms;
}

export function updateUnderwaterMediumUniforms(uniforms, config = {}) {
  const finalConfig = { ...buildUnderwaterMediumDefaults(), ...config };
  uniforms.uMediumColor.value.copy(finalConfig.color);
  uniforms.uMediumExtinction.value.copy(finalConfig.extinction);
  uniforms.uMediumDepthFalloff.value.copy(finalConfig.depthLightAttenuation);
  uniforms.uMediumSunGlow.value = finalConfig.sunGlow;
}
