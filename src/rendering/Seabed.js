import * as THREE from 'three';
import { FullScreenQuad } from 'three/addons/postprocessing/Pass.js';

// 砂の模様1枚が覆う広さ（world unit）。砂紋の間隔は約0.7 unit。
const SAND_TILE = 6;

const sandVertex = /* glsl */`
  varying vec2 vUv;
  void main() {
    vUv = uv;
    gl_Position = vec4(position.xy, 0.0, 1.0);
  }
`;

// 起動時に1度だけ描く。rg=傾き、b=高さ、a=粒と落ち葉などの濃淡。
const sandFragment = /* glsl */`
  varying vec2 vUv;
  const float TAU = 6.2831853;

  vec2 hash2(vec2 p) {
    vec3 p3 = fract(p.xyx * vec3(.1031, .1030, .0973));
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.xx + p3.yz) * p3.zy);
  }

  // period ごとに繰り返す勾配ノイズ。端がつながる。
  float noise(vec2 p, float period) {
    vec2 cell = floor(p);
    vec2 f = fract(p);
    vec2 w = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
    vec4 n;
    for (int i = 0; i < 4; ++i) {
      vec2 corner = vec2(float(i & 1), float(i >> 1));
      vec2 g = hash2(mod(cell + corner, period) + period * 1.7) * 2.0 - 1.0;
      n[i] = dot(g, f - corner);
    }
    return mix(mix(n.x, n.y, w.x), mix(n.z, n.w, w.x), w.y);
  }

  float sandHeight(vec2 uv) {
    float bend = noise(uv * 2.0, 2.0) * 1.1 + noise(uv * 7.0, 7.0) * .45;
    float crest = .5 + .5 * cos(TAU * (uv.y * 9.0 + uv.x + bend));
    float strength = mix(.45, 1.0, smoothstep(-.3, .25, noise(uv * 2.0 + .5, 2.0)));
    return pow(crest, 1.6) * strength
      + noise(uv * 24.0, 24.0) * .16
      + noise(uv * 70.0, 70.0) * .07;
  }

  void main() {
    const float e = 1.0 / 1024.0;
    float h = sandHeight(vUv);
    vec2 slope = vec2(sandHeight(vUv + vec2(e, 0.0)), sandHeight(vUv + vec2(0.0, e))) - h;

    float shade = 1.0 + (hash2(floor(vUv * 512.0)).x - .5) * .22
      + noise(vUv * 150.0, 150.0) * .25;
    // まばらな貝殻の欠片や藻くず。砂紋の谷へ寄る。
    vec2 cell = floor(vUv * 26.0);
    vec2 seed = hash2(cell + 7.0);
    vec2 offset = fract(vUv * 26.0) - (.3 + .4 * seed);
    float turn = seed.x * TAU;
    offset = mat2(cos(turn), -sin(turn), sin(turn), cos(turn)) * offset;
    float bit = 1.0 - smoothstep(.06, .13, length(offset * vec2(1.0, 2.6)) + noise(vUv * 120.0, 120.0) * .08);
    shade -= bit * step(.86, hash2(cell + 31.0).y) * .5 * (1.0 - .6 * h);

    gl_FragColor = vec4(slope / e / 60.0 * .5 + .5, h * .75 + .1, shade * .5);
  }
`;

/** 砂の模様を描いたテクスチャを作る。遠くはmipmapが平らにならす。 */
export function createSandTexture(renderer, lowDetail) {
  const size = lowDetail ? 512 : 1024;
  const target = new THREE.WebGLRenderTarget(size, size, {
    depthBuffer: false,
    wrapS: THREE.RepeatWrapping,
    wrapT: THREE.RepeatWrapping,
    minFilter: THREE.LinearMipmapLinearFilter,
    magFilter: THREE.LinearFilter,
    generateMipmaps: true,
    anisotropy: lowDetail ? 2 : 8,
  });
  const material = new THREE.ShaderMaterial({
    vertexShader: sandVertex,
    fragmentShader: sandFragment,
    depthTest: false,
    depthWrite: false,
    toneMapped: false,
    blending: THREE.NoBlending,
  });
  const quad = new FullScreenQuad(material);
  const previousTarget = renderer.getRenderTarget();
  renderer.setRenderTarget(target);
  try {
    quad.render(renderer);
  } finally {
    renderer.setRenderTarget(previousTarget);
  }
  quad.dispose();
  material.dispose();
  return target;
}

export const SEABED_GLSL = /* glsl */`
uniform sampler2D uSand;
uniform sampler2D uOceanWaves;
uniform float uOceanMetresPerUnit;
uniform float uOceanWaveLastMip;

struct Seabed {
  vec2 slope;
  float shade;
};

Seabed seabedAt(vec2 p) {
  const mat2 turn = mat2(.978, .208, -.208, .978);
  vec4 near = texture2D(uSand, p / ${SAND_TILE.toFixed(1)});
  vec4 other = texture2D(uSand, turn * p / ${(SAND_TILE * 1.37).toFixed(2)} + .37);
  // 向きの違う2枚を広いむらで混ぜ、同じ模様の並びを見せない。
  float broad = texture2D(uSand, p / 97.0 + .13).b;
  float middle = texture2D(uSand, turn * p / 31.0).b;
  float blend = smoothstep(.22, .58, broad * .6 + middle * .4);
  vec4 sand = mix(near, other, blend);
  vec2 slope = mix(near.rg - .5, (other.rg - .5) * turn, blend) * 2.0;

  // 水面の波が集めた光の網目。深いので輪郭はぼける。
  vec2 q = p * uOceanMetresPerUnit;
  float mean = textureLod(uOceanWaves, vec2(.5), uOceanWaveLastMip).r;
  float net = texture2D(uOceanWaves, q / 8.0, 1.5).r + texture2D(uOceanWaves, q.yx / 13.0 + .4, 2.0).r;

  Seabed bed;
  bed.slope = slope * .55;
  bed.shade = sand.a * 2.0
    * (.72 + .5 * sand.b)
    * (.9 + .28 * middle)
    * (1.0 + clamp((net - 2.0 * mean) * .3, -.12, .35));
  return bed;
}
`;
