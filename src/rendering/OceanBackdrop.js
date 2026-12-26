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

// 差し込む光の筋。天球にも物の手前の霞にも同じものを使う。
export const SUN_SHAFTS_GLSL = /* glsl */`
  uniform sampler2D uOceanWaves;
  uniform vec3 uOceanSun;
  uniform float uOceanLevel;
  uniform float uOceanMetresPerUnit;
  uniform float uOceanWaveLastMip;

  // 差し込む光は太陽と平行なので、どの筋も太陽の一点から放射状に伸びて見える。
  // 視線の脇にある層を横への距離ごとに引くと、筋に沿って値が一定になり途切れない。
  float sunShafts(vec3 cameraWorld, vec3 ray) {
    if (cameraWorld.y >= uOceanLevel) return 0.0;
    vec3 eye = (cameraWorld - vec3(0.0, uOceanLevel, 0.0)) * uOceanMetresPerUnit;
    vec3 axisX = normalize(vec3(uOceanSun.y, -uOceanSun.x, 0.0));
    vec3 axisY = cross(uOceanSun, axisX);
    vec2 across = vec2(dot(ray, axisX), dot(ray, axisY));
    float spread = max(length(across), .02);
    vec2 origin = vec2(dot(eye, axisX), dot(eye, axisY));
    float mean = textureLod(uOceanWaves, vec2(.5), uOceanWaveLastMip).r;
    float side = 1.6;
    float sum = 0.0;
    for (int i = 0; i < 6; ++i) {
      float along = side / spread;
      float depth = -(eye.y + ray.y * along);
      float light = smoothstep(0.0, 34.0, depth) * exp(-max(depth, 0.0) * .018 - along * .012);
      vec2 q = origin + across / spread * side;
      sum += (textureLod(uOceanWaves, q / 23.0 + float(i) * .37, 3.2).r - mean) * light;
      side *= 1.75;
    }
    // 見下ろす先は光が届きにくく、太陽の間近では筋が重なって均される。
    float facing = max(dot(ray, uOceanSun), 0.0);
    return sum * .36 * smoothstep(-.7, .15, ray.y) * (1.0 - .55 * facing * facing * facing);
  }
`;

export const OCEAN_SURFACE_GLSL = /* glsl */`
  ${SUN_SHAFTS_GLSL}

  // 媒質が決めた無限遠の色へ、水面の波・太陽・差し込む光を重ねる。
  // 太陽から離れた方向の平均の色は変えない。
  vec3 oceanBackdrop(vec3 water, vec3 ray) {
    if (cameraPosition.y >= uOceanLevel) return water;
    vec3 eye = (cameraPosition - vec3(0.0, uOceanLevel, 0.0)) * uOceanMetresPerUnit;
    float variation = sunShafts(cameraPosition, ray);
    vec3 sun = vec3(0.0);

    // 斜めに見るほど水面までの水が厚くなり、波の模様は霞に消える。
    float reach = ray.y > .05 ? exp(1.1 - 1.1 / ray.y) : 0.0;
    if (reach > .001) {
      float distanceToSurface = -eye.y / ray.y;
      vec2 surface = eye.xz + ray.xz * distanceToSurface;
      // 同じ向きや直角に重ねると織り目に見えるので、半端な角度でずらす。
      const mat2 turnA = mat2(.819, .574, -.574, .819);
      const mat2 turnB = mat2(-.292, .956, -.956, -.292);
      vec2 slope = texture2D(uOceanWaves, surface / 14.0, .8).ba
                 + texture2D(uOceanWaves, turnA * surface / 6.1 + .2, 1.5).ba * turnA * .6
                 + texture2D(uOceanWaves, turnB * surface / 33.0 + .6).ba * turnB * .9;

      // 波の片側だけが空を映して光る。暗い側は浅く、明るい側を強くする。
      float tilt = .6 * slope.x - .8 * slope.y;
      variation += (exp(min(tilt, 1.0) * .75) - 1.08) * .25 * reach;

      // 波が太陽の像を崩し、中心の明るさと周りのきらめきになる。
      vec2 miss = ray.xz - uOceanSun.xz + slope * .1;
      float off = dot(miss, miss);
      sun = vec3(.01, .11, .26) * exp(-off / .12)
          + vec3(.10, .5, .8) * exp(-off / .022)
          + vec3(1.6, 2.2, 2.4) * exp(-off / .0022);
    }
    return water * clamp(1.0 + variation, .6, 2.2) + sun * clamp(1.0 + variation, .5, 1.6);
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
