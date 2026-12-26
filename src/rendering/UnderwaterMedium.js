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
 * Planeの端でも描画距離の外でも別の色が隣り合わず、境目は出ない。
 *
 * 高さにも視線方向にも min / max による頭打ちを置かない。
 * そこを境に傾きが変わると、水平面に沿った線として必ず見えるため。
 * 光の減り方は水面を基準にした素の指数だけで決める。
 *
 * 係数は参照元のメートル系ではなく、このシーンのworld unit系で持つ。
 */
export const UNDERWATER_MEDIUM_GLSL = /* glsl */`
uniform vec3 uMediumColor;
uniform vec3 uMediumExtinction;
uniform vec3 uMediumSunFalloff;
uniform vec3 uMediumSun;
uniform float uMediumVerticalContrast;
uniform float uMediumSunGlow;
uniform float uMediumSurfaceLevel;

// 水面からその高さまで差し込む光の残り。深いほど小さく、常に滑らか。
vec3 underwaterSunReach(float y) {
  return exp(uMediumSunFalloff * (y - uMediumSurfaceLevel));
}

// 視線に沿って積み上がる散乱光。光は水面側から来るので、
// 見上げるほど経路が明るく、見下ろすほど暗い。
// その向き依存は ray.y の一次式だけが決めるので、どの方向にも折れ目は出ない。
vec3 underwaterVeil(vec3 ray, float eyeY, float viewDistance) {
  // 消散係数を0にして媒質を切ったとき 0/0 にしないためだけの下限。
  // 方向にも高さにも依らないので、これが縁を作ることはない。
  vec3 fall = max(
    uMediumExtinction * (1.0 - uMediumVerticalContrast * ray.y),
    vec3(1e-6)
  );
  vec3 path = (1.0 - exp(-fall * viewDistance)) / fall;
  float facing = max(dot(ray, uMediumSun), 0.0);
  float forward = facing * facing;
  return uMediumColor * uMediumExtinction * underwaterSunReach(eyeY) * path
    * (1.0 + uMediumSunGlow * forward * forward);
}

// ray: world空間の正規化した視線。viewDistance: カメラから対象までの距離。
// eyeY: カメラのworld Y。
vec3 underwaterMedium(vec3 color, vec3 ray, float viewDistance, float eyeY) {
  float targetY = eyeY + ray.y * viewDistance;
  return color * underwaterSunReach(targetY) * exp(-uMediumExtinction * viewDistance)
    + underwaterVeil(ray, eyeY, viewDistance);
}
`;

export function buildUnderwaterMediumDefaults() {
  return {
    // 水面を水平に見たときの水の色。上下の色はこの色から式が決める。
    color: new THREE.Color('#16324f'),
    // world unit あたりの消散係数。赤から先に失われる。
    extinction: new THREE.Vector3(0.044, 0.026, 0.014),
    // 見上げと見下ろしの明暗差。消散係数に対する比で、1に近いほど差が大きい。
    verticalContrast: 0.82,
    // 深さ1 unit あたり、水面から差し込む光が失われる割合。
    sunFalloff: new THREE.Vector3(0.004, 0.0018, 0.0007),
    // 太陽を正面に見たときに散乱光へ上乗せする割合。
    sunGlow: 0.25,
    surfaceLevel: 100,
  };
}

export function createUnderwaterMediumUniforms(config) {
  const uniforms = {
    uMediumColor: { value: new THREE.Color() },
    uMediumExtinction: { value: new THREE.Vector3() },
    uMediumSunFalloff: { value: new THREE.Vector3() },
    uMediumSun: { value: OCEAN_SUN_DIRECTION },
    uMediumVerticalContrast: { value: 0 },
    uMediumSunGlow: { value: 0 },
    uMediumSurfaceLevel: { value: 0 },
  };
  updateUnderwaterMediumUniforms(uniforms, config);
  return uniforms;
}

export function updateUnderwaterMediumUniforms(uniforms, config = {}) {
  const finalConfig = { ...buildUnderwaterMediumDefaults(), ...config };
  uniforms.uMediumColor.value.copy(finalConfig.color);
  uniforms.uMediumExtinction.value.copy(finalConfig.extinction);
  uniforms.uMediumSunFalloff.value.copy(finalConfig.sunFalloff);
  // 1 以上にすると見上げたときの減衰が 0 を跨いで発散する。
  uniforms.uMediumVerticalContrast.value = THREE.MathUtils.clamp(
    Number(finalConfig.verticalContrast) || 0,
    0,
    0.97,
  );
  uniforms.uMediumSunGlow.value = finalConfig.sunGlow;
  uniforms.uMediumSurfaceLevel.value = finalConfig.surfaceLevel;
}

/**
 * 不透明な物の色へ、目までの水を重ねる。MeshStandardMaterial用。
 * 描いた後に深度から掛けると、魚と背景が混ざった縁の画素で距離を取り違える。
 */
export function applyUnderwaterMediumToShader(shader, uniforms) {
  Object.assign(shader.uniforms, uniforms);
  shader.fragmentShader = shader.fragmentShader
    .replace('#include <common>', `#include <common>\n${UNDERWATER_MEDIUM_GLSL}`)
    .replace(
      '#include <opaque_fragment>',
      `#include <opaque_fragment>
float waterDistance = length(vViewPosition);
gl_FragColor.rgb = underwaterMedium(
  gl_FragColor.rgb,
  inverseTransformDirection(-vViewPosition / max(waterDistance, 1e-5), viewMatrix),
  waterDistance,
  cameraPosition.y
);`
    );
}
