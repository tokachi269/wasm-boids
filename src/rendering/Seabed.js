import * as THREE from 'three';
import { mergeVertices } from 'three/addons/utils/BufferGeometryUtils.js';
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

const DUNE_DEPTH = 2.6; // 砂丘の頂から谷底までの深さ

/**
 * 海底の起伏。戻り値は基準の高さからの差。
 * 魚が避ける海底は平面なので、魚の泳ぐ範囲ではそこより上へ出さない。
 * 泳ぐ範囲の外では緩やかに盛り上がり、霞の奥に丘が見える。
 */
export function duneHeight(x, z) {
  const u = x + 7 * Math.sin(z * 0.043 + 1.3) + 2 * Math.sin(z * 0.13);
  const v = z + 6 * Math.sin(x * 0.051 + 4.1);
  const wave = (phase) => 0.5 + 0.5 * Math.sin(phase);
  const long = wave(u * 0.12 + v * 0.05 + 0.6);
  const cross = wave(v * 0.17 - u * 0.06 + 2.0);
  const small = wave(u * 0.33 + v * 0.21);
  const outside = THREE.MathUtils.smoothstep(Math.hypot(x, z), 38, 120);
  return DUNE_DEPTH * (long * 0.55 + cross * 0.33 + small * 0.12 - 1)
    + outside * (2 + 7 * long * cross);
}

/** 起伏のある海底の形。視点の近くほど細かく区切る。 */
export function createSeabedGeometry(lowDetail) {
  const half = 400;
  const geometry = new THREE.PlaneGeometry(2, 2, lowDetail ? 90 : 160, lowDetail ? 90 : 160);
  geometry.rotateX(-Math.PI / 2);
  const position = geometry.attributes.position;
  const spread = (t) => half * t * (0.28 + 0.72 * t * t);
  for (let i = 0; i < position.count; ++i) {
    const x = spread(position.getX(i));
    const z = spread(position.getZ(i));
    position.setXYZ(i, x, duneHeight(x, z), z);
  }
  geometry.computeVertexNormals();
  geometry.computeBoundingSphere();
  return geometry;
}

// 岩の形。丸石にならないよう、向きの違う平らな割れ目で削る。
function createRockGeometry() {
  const sphere = new THREE.IcosahedronGeometry(1, 9);
  // 面ごとの法線とuvを捨て、同じ場所の頂点をつなぐ。
  sphere.deleteAttribute('uv');
  sphere.deleteAttribute('normal');
  const geometry = mergeVertices(sphere);
  const position = geometry.attributes.position;
  const p = new THREE.Vector3();
  const cuts = [[.9, .3, .2, .78], [-.7, .5, .5, .74], [.1, .95, -.3, .62], [-.3, .4, -.9, .8], [.5, -.1, .85, .82], [-.95, -.1, -.2, .85]]
    .map(([x, y, z, reach]) => ({ normal: new THREE.Vector3(x, y, z).normalize(), reach }));
  for (let i = 0; i < position.count; ++i) {
    p.fromBufferAttribute(position, i);
    for (const { normal, reach } of cuts) {
      const over = p.dot(normal) - reach;
      if (over > 0) p.addScaledVector(normal, -over * .85);
    }
    const rough = Math.sin(p.x * 7 + 3 * Math.sin(p.y * 5)) * Math.sin(p.z * 8 + 2 * Math.sin(p.x * 6)) * .05
      + Math.sin(p.x * 19 + p.y * 13) * Math.sin(p.z * 23 - p.y * 11) * .02;
    p.multiplyScalar(1 + rough);
    position.setXYZ(i, p.x, p.y, p.z);
  }
  geometry.computeVertexNormals();
  return geometry;
}

/**
 * 砂に埋もれた岩をまばらに置く。魚の泳ぐ範囲では砂丘の谷だけに置き、
 * 魚が避ける平面より上へ出さない。
 */
export function createRocks(material, lowDetail) {
  let state = 20;
  const random = () => {
    state = (state * 16807) % 2147483647;
    return state / 2147483647;
  };
  const clusters = lowDetail ? 14 : 26;
  const perCluster = 6;
  const rocks = new THREE.InstancedMesh(createRockGeometry(), material, clusters * perCluster);
  const pose = new THREE.Object3D();
  let count = 0;
  for (let c = 0; c < clusters; ++c) {
    const angle = random() * Math.PI * 2;
    const distance = 9 + 75 * random();
    const main = 0.7 + 2.6 * random() * random();
    for (let i = 0; i < perCluster; ++i) {
      const size = i === 0 ? main : main * (0.12 + 0.45 * random() * random());
      const around = random() * Math.PI * 2;
      const away = i === 0 ? 0 : main * (0.8 + 1.6 * random());
      const x = Math.cos(angle) * distance + Math.cos(around) * away;
      const z = Math.sin(angle) * distance + Math.sin(around) * away;
      const ground = duneHeight(x, z);
      const height = size * (0.45 + 0.35 * random());
      const top = ground + height * 0.6;
      if (top > -0.1 && Math.hypot(x, z) < 42) continue;
      pose.position.set(x, ground - height * 0.3, z);
      pose.rotation.set(random() * 0.5, random() * Math.PI * 2, random() * 0.5);
      pose.scale.set(size * (0.8 + 0.5 * random()), height, size);
      pose.updateMatrix();
      rocks.setMatrixAt(count++, pose.matrix);
    }
  }
  rocks.count = count;
  rocks.computeBoundingSphere();
  return rocks;
}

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

Seabed seabedAt(vec3 position, float groundLevel) {
  vec2 p = position.xz;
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
  // 砂紋は砂丘の頂で強く、細かい泥のたまる谷では弱く暗い。
  float crest = smoothstep(-2.2, -.5, position.y - groundLevel);
  bed.slope = slope * mix(.25, .55, crest);
  bed.shade = sand.a * 2.0 * mix(.62, 1.08, crest)
    * (.72 + .5 * sand.b)
    * (.9 + .28 * middle)
    * (1.0 + clamp((net - 2.0 * mean) * .3, -.12, .35));
  return bed;
}
`;
