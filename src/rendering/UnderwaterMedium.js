import * as THREE from 'three';
import { OCEAN_SUN_DIRECTION } from './OceanBackdrop.js';

/**
 * 海中の媒質。視線に沿った減衰と散乱をひとつの式で扱う。
 *
 * RGBごとの指数減衰、物体を暗くするのではなく視線へ足す散乱光、
 * 太陽方向で強まる前方散乱は Abyssal Garden (MIT) の `fogIn` に倣う。
 * Copyright (c) 2026 Maksymilian Dendura. See licenses/abyssal-garden.txt.
 * https://github.com/Noniv/abyssal-garden/tree/a596354eff400d458bc2aeb9bdf5e0a9734b2bcf
 *
 * 散乱光の色は定数ではなく天球と同じグラデーションを視線方向で引く。
 * 無限遠の色の定義を天球と共有することで、Planeの端や描画距離の外で
 * 背景と別の色が隣り合わず、境目ができない。
 * 参照元の高さ方向の解析積分は、水面までの距離が視程よりずっと遠い
 * このシーンでは成り立たないため、その役目は天球のグラデーションが持つ。
 */
export const UNDERWATER_MEDIUM_GLSL = /* glsl */`
uniform sampler2D uMediumBackdrop;
uniform vec3 uMediumExtinction;
uniform vec3 uMediumDepthFalloff;
uniform vec3 uMediumSun;
uniform float uMediumSunGlow;
uniform float uMediumSurfaceLevel;

// 天球と同じ割り当て（v = 1 - θ/π）でグラデーションを引く。
vec3 underwaterBackdrop(vec3 ray) {
  // 1/PI。postprocess側は <common> を持たないので定数で書く。
  float v = 1.0 - acos(clamp(ray.y, -1.0, 1.0)) * 0.3183098861837907;
  return texture2D(uMediumBackdrop, vec2(0.5, v)).rgb;
}

// ray: world空間の正規化した視線。viewDistance: カメラから対象までの距離。
// eyeHeight: 水面を0としたカメラの高さ（水中では負）。
vec3 underwaterMedium(vec3 color, vec3 ray, float viewDistance, float eyeHeight) {
  // 対象へ届く太陽光は、その対象が沈んでいる深さだけ失われる。
  float targetHeight = eyeHeight + ray.y * viewDistance;
  vec3 sunReach = exp(uMediumDepthFalloff * min(targetHeight, 0.0));

  // 視線に沿って積み上がる散乱光。遠方では背景そのものへ収束する。
  vec3 transmittance = exp(-uMediumExtinction * viewDistance);
  float facing = max(dot(ray, uMediumSun), 0.0);
  float forward = facing * facing;
  vec3 veil = underwaterBackdrop(ray) * (1.0 + uMediumSunGlow * forward * forward);

  return color * sunReach * transmittance + veil * (1.0 - transmittance);
}
`;

export function buildUnderwaterMediumDefaults() {
  return {
    backdrop: null,
    // world unit あたりの消散係数。赤から先に失われる。
    extinction: new THREE.Vector3(0.044, 0.026, 0.014),
    // 深さ1 unit あたり、差し込む光が失われる割合。
    depthLightAttenuation: new THREE.Vector3(0.004, 0.0018, 0.0007),
    // 太陽を正面に見たときに散乱光へ上乗せする割合。
    sunGlow: 0.25,
    surfaceLevel: 100,
  };
}

export function createUnderwaterMediumUniforms(config) {
  const uniforms = {
    uMediumBackdrop: { value: null },
    uMediumExtinction: { value: new THREE.Vector3() },
    uMediumDepthFalloff: { value: new THREE.Vector3() },
    uMediumSun: { value: OCEAN_SUN_DIRECTION },
    uMediumSunGlow: { value: 0 },
    uMediumSurfaceLevel: { value: 0 },
  };
  updateUnderwaterMediumUniforms(uniforms, config);
  return uniforms;
}

export function updateUnderwaterMediumUniforms(uniforms, config = {}) {
  const finalConfig = { ...buildUnderwaterMediumDefaults(), ...config };
  uniforms.uMediumBackdrop.value = finalConfig.backdrop;
  uniforms.uMediumExtinction.value.copy(finalConfig.extinction);
  uniforms.uMediumDepthFalloff.value.copy(finalConfig.depthLightAttenuation);
  uniforms.uMediumSunGlow.value = finalConfig.sunGlow;
  uniforms.uMediumSurfaceLevel.value = finalConfig.surfaceLevel;
}
