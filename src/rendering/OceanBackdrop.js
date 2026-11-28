import * as THREE from 'three';
import { FullScreenQuad } from 'three/addons/postprocessing/Pass.js';

// Wave texture and light projection adapted from Abyssal Garden (MIT).
// Copyright (c) 2026 Maksymilian Dendura. See licenses/abyssal-garden.txt.
// https://github.com/Noniv/abyssal-garden/tree/a596354eff400d458bc2aeb9bdf5e0a9734b2bcf
export const OCEAN_SUN_DIRECTION = new THREE.Vector3(0.27, 1, -0.24).normalize();
const ABYSSAL_GROUND_Y = -45.5;

const wavesFragment = /* glsl */`
  varying vec2 vUv;
  uniform float uTime;

  const float TAU = 6.2831853;
  const vec3 WK[10] = vec3[10](
    vec3(1., 2., 1.), vec3(-2., 1., .9), vec3(3., 1., .6), vec3(1., -4., .5),
    vec3(4., 3., .4), vec3(-3., 5., .32), vec3(6., -2., .28), vec3(5., 7., .2),
    vec3(-8., 3., .18), vec3(2., 11., .14)
  );

  float caustic(vec2 uv, float time) {
    vec2 p = uv * TAU;
    vec2 i = p;
    float c = 0.0;
    for (int n = 1; n <= 5; ++n) {
      float tt = time * (1.0 - 3.5 / float(n));
      i = p + vec2(cos(tt - i.x) + sin(tt + i.y), sin(tt - i.y) + cos(tt + i.x));
      float s = sin(i.x + tt);
      float k = cos(i.y + tt);
      c += abs(s * k) / (1.25 * sqrt(s * s + k * k) + 1e-4);
    }
    return pow(abs(1.17 - pow(c / 5.0, 1.4)), 8.0);
  }

  void main() {
    float c = caustic(vUv, uTime * .45 + 23.0);
    vec2 wu = vUv + .02 * vec2(sin(TAU * (vUv.y * 2.0 + .1 * uTime)),
                               cos(TAU * (vUv.x * 3.0 - .07 * uTime)));
    vec2 slope = vec2(0.0);
    for (int i = 0; i < 10; ++i) {
      vec3 k = WK[i];
      float direction = (i & 1) == 0 ? 1.0 : -1.0;
      slope += k.xy * k.z * cos(dot(k.xy, wu) * TAU
        + uTime * (.5 + .35 * sqrt(length(k.xy))) * direction + float(i) * 1.7);
    }
    gl_FragColor = vec4(c, c, slope * .06);
  }
`;

const fullscreenVertex = /* glsl */`
  varying vec2 vUv;
  void main() {
    vUv = uv;
    gl_Position = vec4(position.xy, 0.0, 1.0);
  }
`;

const surfaceFragment = /* glsl */`
  varying vec3 vOceanWorldPosition;
  uniform sampler2D uOceanWaves;
  uniform vec3 uOceanSun;
  uniform float uOceanLevel;
  uniform float uOceanMetresPerUnit;
  uniform float uOceanWaveLastMip;

  // 参照元より高いmipを引き、光芒を太く柔らかい帯に寄せる。
  // 細かいcausticをそのまま出すと、天球では迷彩柄のような粒に見える。
  float shaftPattern(vec2 q) {
    float broad = textureLod(uOceanWaves, q / 27.0, 3.5).r;
    float detail = textureLod(uOceanWaves, q.yx / 11.0 + 0.3, 3.0).r;
    return smoothstep(.3, .7, broad) * smoothstep(.15, .6, detail);
  }

  float shaftContrast(vec3 eye, vec3 ray, float distanceToSurface) {
    // 参照元の低精度な積分をそのまま使い、環境光を足す代わりに
    // 波テクスチャの平均値を引いて、天球の明度差だけを残す。
    const int samples = 12;
    const float greenScatter = .0235;
    const float greenDepth = .0245;
    float stepSize = min(distanceToSurface, 120.0) / float(samples);
    vec2 sunSlope = uOceanSun.xz / uOceanSun.y;
    vec2 stepXZ = (ray.xz - sunSlope * ray.y) * stepSize;
    vec2 q = eye.xz - sunSlope * eye.y + .5 * stepXZ;
    float mean = textureLod(uOceanWaves, vec2(.5), uOceanWaveLastMip).r;
    float ambient = smoothstep(.3, .7, mean) * smoothstep(.15, .6, mean);
    float extinction = greenDepth * ray.y / uOceanSun.y - greenScatter;
    float attenuationStep = exp(extinction * stepSize);
    float attenuation = exp(greenDepth * eye.y / uOceanSun.y + extinction * .5 * stepSize);
    float sum = 0.0;
    for (int i = 0; i < samples; ++i) {
      sum += attenuation * (shaftPattern(q) - ambient);
      attenuation *= attenuationStep;
      q += stepXZ;
    }
    float facing = max(dot(ray, uOceanSun), 0.0);
    float phase = .2 + 2.0 * facing * facing * facing;
    return sum * stepSize * greenScatter * 6.0 * .54 * phase;
  }

  // 水面を透かして見える明度の変動。グラデーションの色はそのまま使い、
  // 明度だけを動かすので天球のパレットと端の色は変わらない。
  // 波が消える境界はSnell窓（water->air の全反射）が決め、
  // 天球テクスチャのどのバンドに当たるかには依存しない。
  float oceanSurfaceVariation() {
    if (cameraPosition.y >= uOceanLevel) return 0.0;

    vec3 ray = normalize(vOceanWorldPosition - cameraPosition);
    if (ray.y <= 0.0) return 0.0;
    vec3 eye = (cameraPosition - vec3(0.0, uOceanLevel, 0.0)) * uOceanMetresPerUnit;
    float distanceToSurface = -eye.y / ray.y;
    if (distanceToSurface >= 260.0) return 0.0;

    vec2 surface = eye.xz + ray.xz * distanceToSurface;
    vec2 slope = (texture2D(uOceanWaves, surface / 13.0).ba
                + texture2D(uOceanWaves, surface.yx / 4.7 + .2).ba * .7
                + texture2D(uOceanWaves, surface / 37.0 + .6).ba * .8)
               * (1.0 - smoothstep(60.0, 260.0, distanceToSurface));

    vec3 normal = normalize(vec3(-slope.x * .8, -1.0, -slope.y * .8));
    float incidence = clamp(dot(ray, -normal), 0.0, 1.0);
    float k = 1.0 - 1.769 * (1.0 - incidence * incidence);
    float window = smoothstep(0.0, .22, k);
    float fresnel = pow(1.0 - sqrt(max(k, 0.0)), 5.0);
    // 参照元は屈折した空のサンプル位置をずらすが、ここは天球の明度を動かすため、
    // 同じ利得だと飽和して縁の立った斑点になる。飽和しない範囲まで利得を下げる。
    float ripple = clamp(1.0 + 1.5 * (.6 * slope.x - .8 * slope.y), .55, 1.6) - 1.0;
    float reach = 1.0 - smoothstep(180.0, 260.0, distanceToSurface);

    // 元の天球は上側がなめらかな光だったので、波は陰影を添える程度に留める。
    return (ripple * .5 * window * (1.0 - fresnel)
          + shaftContrast(eye, ray, distanceToSurface)) * reach;
  }
`;

export class OceanSurface {
  constructor({ surfaceLevel, groundLevel, lowDetail }) {
    const size = lowDetail ? 256 : 512;
    this.waves = new THREE.WebGLRenderTarget(size, size, {
      type: THREE.HalfFloatType,
      depthBuffer: false,
      wrapS: THREE.RepeatWrapping,
      wrapT: THREE.RepeatWrapping,
      minFilter: THREE.LinearMipmapLinearFilter,
      magFilter: THREE.LinearFilter,
      generateMipmaps: true,
    });
    this.uniforms = {
      uOceanWaves: { value: this.waves.texture },
      uOceanSun: { value: OCEAN_SUN_DIRECTION },
      uOceanLevel: { value: surfaceLevel },
      uOceanMetresPerUnit: { value: -ABYSSAL_GROUND_Y / (surfaceLevel - groundLevel) },
      uOceanWaveLastMip: { value: Math.log2(size) },
    };
    this.waveMaterial = new THREE.ShaderMaterial({
      vertexShader: fullscreenVertex,
      fragmentShader: wavesFragment,
      uniforms: { uTime: { value: 0 } },
      depthTest: false,
      depthWrite: false,
      toneMapped: false,
      blending: THREE.NoBlending,
    });
    this.waveQuad = new FullScreenQuad(this.waveMaterial);
    this.waveTime = null;
  }

  patch(material) {
    material.onBeforeCompile = (shader) => {
      Object.assign(shader.uniforms, this.uniforms);
      shader.vertexShader = shader.vertexShader
        .replace('#include <common>', '#include <common>\nvarying vec3 vOceanWorldPosition;')
        .replace('#include <project_vertex>', `#include <project_vertex>
          vOceanWorldPosition = (modelMatrix * vec4(transformed, 1.0)).xyz;`);
      shader.fragmentShader = shader.fragmentShader
        .replace('#include <common>', `#include <common>\n${surfaceFragment}`)
        .replace('#include <map_fragment>', `#include <map_fragment>
          diffuseColor.rgb *= clamp(1.0 + oceanSurfaceVariation(), 0.78, 1.5);`);
    };
    material.customProgramCacheKey = () => 'ocean-surface-gradient';
  }

  renderWaves(renderer, time) {
    if (time === this.waveTime) return;
    this.waveMaterial.uniforms.uTime.value = time;
    const previousTarget = renderer.getRenderTarget();
    renderer.setRenderTarget(this.waves);
    try {
      this.waveQuad.render(renderer);
    } finally {
      renderer.setRenderTarget(previousTarget);
    }
    this.waveTime = time;
  }

  dispose() {
    this.waveQuad.dispose();
    this.waveMaterial.dispose();
    this.waves.dispose();
  }
}
