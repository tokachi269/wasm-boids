import * as THREE from 'three';
import { applyUnderwaterSunVariationToShader } from './UnderwaterSunVariation.js';
import { applyUnderwaterMediumToShader } from './UnderwaterMedium.js';
import { fishModelOf } from '../state/flockDefaults.mjs';

const FULL_TURN = Math.PI * 2;
const TWO_SIDED_NORMAL = THREE.ShaderChunk.normal_fragment_begin
  .replace('gl_FrontFacing ? 1.0 : - 1.0', '1.0');
const MAX_SPECIES = 16; // シェーダーへ渡す種ごとの見た目の上限
// モデルはどれも同じ全長で、頭の先が z=MODEL_HEAD。
const MODEL_LENGTH = 0.4853;
const MODEL_HEAD = 0.151;
const SIMULATION_CLOCK = 5; // シミュレーション内部の時計は実時間の5倍で進む
// 尾を1回振って進む距離 (体長)。魚はほぼ一定で、速く泳ぐときは振る回数を増やす。
const BODY_LENGTHS_PER_BEAT = 1;
const TAIL_AMPLITUDE = 0.1; // 巡航中の尾の振れ幅 (体長)
// 惰性で進むときに遅くなる速さ (1/秒)。boid_unit.cpp の kWaterDrag を実時間に直した値。
const WATER_DRAG = 0.5;
// 体が泳いだ道筋に沿って曲がる割合。残りは横滑りになる。
const TURN_FOLLOW = 0.6;
// 泳ぎ方。体のどこから波打つか (大きいほど尾の近くだけ)、体に乗る波の数、曲がれる限度 (頭から尾まで、rad)
const SWIM_STYLES = {
  slender: { concentration: 1.9, waves: 1.0, flexibility: 1.1 }, // 細長い魚は体の前のほうから波打つ
  standard: { concentration: 2.4, waves: 0.9, flexibility: 0.9 },
  deep: { concentration: 2.8, waves: 0.8, flexibility: 0.8 }, // 体高のある魚は体の後ろ半分
  cruiser: { concentration: 3.6, waves: 0.75, flexibility: 0.55 }, // 大型の回遊魚は硬い体で尾だけを強く振る
};
const MODEL_SWIM_STYLE = {
  kamasu: 'slender',
  isaki: 'deep',
  madai: 'deep',
  katsuo: 'cruiser',
  kanpachi: 'cruiser',
  buri: 'cruiser',
};
// 頭から尾への位置 s (0〜1) での背骨。xy=横と前後の位置、zw=その場所の体の右向き (横, 前後)。
const SPINE_SHADER = `
attribute vec4 instancePos;
attribute vec4 instanceQuat;
attribute vec4 instanceSwim;
uniform vec4 uSpeciesLook[${MAX_SPECIES}];
uniform vec2 uSpeciesSwim[${MAX_SPECIES}];
vec3 quatTransform(vec3 v, vec4 q) {
  vec3 t = 2.0 * cross(q.xyz, v);
  return v + q.w * t + cross(q.xyz, t);
}
vec4 spineAt(float z) {
  float s = clamp((${MODEL_HEAD} - z) / ${MODEL_LENGTH}, 0.0, 1.0);
  vec2 style = uSpeciesSwim[int(instanceSwim.z + 0.5)];
  // 頭はわずかに、尾へ向かうほど大きく振れる。波は頭から尾へ伝わる。
  float rise = pow(s, style.x - 1.0);
  float width = instanceSwim.x * (0.2 * (1.0 - s) * (1.0 - s) + rise * s);
  float widthSlope = instanceSwim.x * (0.4 * (s - 1.0) + style.x * rise);
  float wave = instancePos.w - style.y * s;
  // 曲がるときは、体が弧に沿う。
  float back = -z / ${MODEL_LENGTH};
  float bend = instanceSwim.y;
  float side = width * sin(wave) + 0.5 * bend * back * back;
  float slope = widthSlope * sin(wave) - width * style.y * cos(wave) + bend * back;
  float shorten = bend * bend * back * back * back / 6.0;
  return vec4(side * ${MODEL_LENGTH}, (shorten - back) * ${MODEL_LENGTH}, vec2(1.0, slope) / sqrt(1.0 + slope * slope));
}`;
// GPU へ送る1匹分の並び: 位置(3) 尾の位相(1) 向き(4) 振れ幅・曲がり・種番号・個体差(4)
const INSTANCE_STRIDE = 12;
// 次のフレームまで覚えておく、泳いで見える魚1匹分の並び: 速度(3) 曲がり(1) 尾の位相(1) 推力(1)
const MEMORY_STRIDE = 6;
// 前のフレームでの描き方。遠くの動かない魚は、重い泳ぎの記憶に触れずこれだけを見る。
const NEAR = 1;
const FAR = 2;
const SWIMMING = 4;

/**
 * Boid のインスタンシング描画管理クラス。
 * 魚のモデルごとに近距離用と遠距離用のメッシュを持ち、三重バッファで更新し、泳ぐ動きを頂点シェーダーへ加えます。
 */
export class BoidInstancing {
  constructor({
    sunVariation,
    mediumUniforms,
    tripleBufferSize = 3,       // インスタンス更新に用いるバッファ数（遅延許容量）
    lodNearDistanceSq = 4,       // ハイポリ表示に切り替える距離²（約2m）
    lodMidDistanceSq = 25,       // LOD メッシュ＋アニメを行う距離²（約5m）
    forceLowLod = false,         // 狭い画面では距離に関係なくローポリを使う
  } = {}) {
    this.sunVariation = sunVariation;
    this.mediumUniforms = mediumUniforms;
    this.tripleBufferSize = tripleBufferSize;
    this.lodNearDistanceSq = lodNearDistanceSq;
    this.lodMidDistanceSq = lodMidDistanceSq;
    this.forceLowLod = Boolean(forceLowLod);
    this.streamUsage = THREE.StreamDrawUsage ?? THREE.DynamicDrawUsage;

    this.scene = null;

    this.models = new Map(); // モデル名 → { near, far } の形と材質。届いた順に入る
    this.groups = new Map(); // モデル名 → { capacity, near, far }。near/far は描画する1組
    this.instancingMaterials = new Set();
    this.shadowsEnabled = true;

    this.memory = null; // stable ID で引く、個体ごとの記憶
    this.bufferCursor = 0;
    this.swimEnabled = true;
    this.swimTime = 0;
    this.previousSwimTime = 0;

    // 種番号で引く見た目。xyz=模様へ掛ける色、w=モデルの倍率
    this.speciesLook = {
      value: Array.from({ length: MAX_SPECIES }, () => new THREE.Vector4(1, 1, 1, 1)),
    };
    this.speciesGroups = [];
    // 種番号で引く泳ぎ方。x=波打ちの寄り方、y=頭から尾までの位相差
    this.speciesSwim = {
      value: Array.from({ length: MAX_SPECIES }, () => new THREE.Vector2(2, 6)),
    };
    this.speciesMotion = [];
  }

  /** 種ごとの大きさ・色・モデルを反映する。描画中の組は残す。個体数やモデルの変更後は init が必要。 */
  setSpecies(speciesList) {
    const tint = new THREE.Color();
    for (const group of this.groups.values()) group.capacity = 0;
    this.speciesGroups = speciesList.slice(0, MAX_SPECIES).map((species, index) => {
      const scale = species.bodyScale ?? 1;
      tint.set(species.bodyTint ?? '#ffffff');
      this.speciesLook.value[index].set(tint.r, tint.g, tint.b, scale);
      const model = fishModelOf(species);
      const style = SWIM_STYLES[MODEL_SWIM_STYLE[model] ?? 'standard'];
      this.speciesSwim.value[index].set(style.concentration, style.waves * FULL_TURN);
      // 1秒に進む体長へ直す倍率と、巡航の速さに対する割合へ直す倍率。
      this.speciesMotion[index] = {
        bodyLengths: SIMULATION_CLOCK / (MODEL_LENGTH * scale),
        effort: 1 / Math.max(species.maxSpeed || 0, 0.01),
        flexibility: style.flexibility,
      };
      if (!this.groups.has(model)) this.groups.set(model, { capacity: 0, near: null, far: null });
      const group = this.groups.get(model);
      group.capacity += Math.max(0, species.count || 0);
      return group;
    });
  }

  /** 読み込んだモデルを登録する。描画中なら、その魚はここから見え始める。 */
  addModel(name, { near, far }) {
    this.models.set(name, { near, far });
    if (this.scene) this.createGroupMeshes(name);
  }

  init(scene) {
    if (!scene) {
      console.error('BoidInstancing.init: missing scene.');
      return false;
    }
    this.dispose();
    this.scene = scene;
    for (const name of this.groups.keys()) this.createGroupMeshes(name);
    return true;
  }

  createGroupMeshes(name) {
    const group = this.groups.get(name);
    const model = this.models.get(name);
    if (!group || !model || group.near || group.capacity === 0) return;
    group.near = this.createLane(model.near, group.capacity);
    group.far = this.createLane(model.far, group.capacity);
    this.setShadowsEnabled(this.shadowsEnabled);
  }

  createLane(source, capacity) {
    const material = source.material.clone();
    if (material.userData.sidePhoto) material.defines.SIDE_PHOTO = '';
    this.patchMaterial(material);
    const mesh = new THREE.InstancedMesh(source.geometry.clone(), material, capacity);
    mesh.frustumCulled = false;
    mesh.customDepthMaterial = this.createDepthMaterial(material);
    mesh.customDistanceMaterial = this.createDistanceMaterial(material);
    mesh.instanceMatrix.setUsage(THREE.StaticDrawUsage);
    const buffers = Array.from({ length: this.tripleBufferSize }, () =>
      new THREE.InstancedInterleavedBuffer(new Float32Array(capacity * INSTANCE_STRIDE), INSTANCE_STRIDE)
        .setUsage(this.streamUsage));
    this.applyBuffer(mesh, buffers[0]);
    // update で詰めるまでは描画しない
    mesh.count = 0;
    mesh.visible = false;
    this.scene.add(mesh);
    return { mesh, buffers, boids: new Uint32Array(capacity) };
  }

  /** 描画中の組。boids[i] は mesh の i 番目に描いた個体の番号。 */
  getLanes() {
    return [...this.groups.values()].flatMap(({ near, far }) => (near ? [near, far] : []));
  }

  /** 影を落とすのは近くの魚だけ。 */
  setShadowsEnabled(enabled) {
    this.shadowsEnabled = enabled;
    for (const { near, far } of this.groups.values()) {
      if (!near) continue;
      near.mesh.castShadow = near.mesh.receiveShadow = enabled;
      far.mesh.castShadow = far.mesh.receiveShadow = false;
    }
  }

  /**
   * シミュレーションの結果を三重バッファへ詰める。近い魚と遠い魚を別の組へ詰め、
   * GPU が描くインスタンスを必要な数だけにする。
   * 全個体を毎フレーム通るので、ループの中で配列やオブジェクトを作らない。
   */
  update({
    count,
    positions,
    orientations,
    velocities,
    stableIds,
    speciesIds,
    cameraPosition,
    preserveLod = false,
  }) {
    if (!positions || !orientations || !velocities || !stableIds || !speciesIds) return;

    const currentIndex = this.bufferCursor;
    this.bufferCursor = (currentIndex + 1) % this.tripleBufferSize;

    const { memory, drawn } = this.memoryFor(count);
    const lanes = this.getLanes();
    for (const lane of lanes) this.beginWrite(lane, currentIndex);

    const { x: camX, y: camY, z: camZ } = cameraPosition;
    const { speciesGroups, speciesMotion, swimEnabled } = this;
    // 大きい魚は遠くでも大きく見えるので、体長に比例した距離で切り替える。
    const nearSq = speciesGroups.map((_, id) =>
      this.forceLowLod ? 0 : this.lodNearDistanceSq * this.speciesLook.value[id].w ** 2);
    // 個体数が多いときは、遠い魚の尾を動かさない。
    const midSq = speciesGroups.map((_, id) =>
      count >= 30000 ? 0 : this.lodMidDistanceSq * this.speciesLook.value[id].w ** 2);
    // 停止中に近距離用から遠距離用へ落とさない。
    const keepNear = preserveLod && !this.forceLowLod;

    // 停止中は0。タブ復帰などの大きな飛びで尾が暴れないよう上限を置く。
    const swimDt = Math.min(Math.max(this.swimTime - this.previousSwimTime, 0), 0.1);
    this.previousSwimTime = this.swimTime;
    const phaseStep = (swimDt * FULL_TURN) / BODY_LENGTHS_PER_BEAT;
    const thrustBlend = 1 - Math.exp(-swimDt * 12);
    const turnBlend = 1 - Math.exp(-swimDt * 10);
    const maxTurn = 6 * swimDt; // 1フレームで曲げに使う向きの変化の上限 (rad)
    const inverseDt = swimDt > 0 ? 1 / swimDt : 0;

    for (let i = 0; i < count; i++) {
      const i3 = i * 3;
      const i4 = i * 4;
      const id = stableIds[i];
      const species = speciesIds[i];
      const group = speciesGroups[species];
      if (!group) continue;

      const px = positions[i3];
      const py = positions[i3 + 1];
      const pz = positions[i3 + 2];
      const dx = px - camX;
      const dy = py - camY;
      const dz = pz - camZ;
      const distSq = dx * dx + dy * dy + dz * dz;
      const isNear = distSq < nearSq[species] || (keepNear && !(drawn[id] & FAR));

      let amplitude = 0;
      let bend = 0;
      let phase = 0;
      const swims = swimEnabled && (isNear || distSq < midSq[species]);
      if (swims) {
        const m = id * MEMORY_STRIDE;
        const vx = velocities[i3];
        const vy = velocities[i3 + 1];
        const vz = velocities[i3 + 2];
        const motion = speciesMotion[species];
        const speed = Math.sqrt(vx * vx + vy * vy + vz * vz);
        // 前フレームからの水平の向きの変化。1フレーム分は小さいので角度を正接で近似する。
        const wasSwimming = drawn[id] & SWIMMING;
        const oldX = wasSwimming ? memory[m] : vx;
        const oldY = wasSwimming ? memory[m + 1] : vy;
        const oldZ = wasSwimming ? memory[m + 2] : vz;
        const cross = oldZ * vx - oldX * vz;
        const dot = oldX * vx + oldY * vy + oldZ * vz;
        let angle = dot > 1e-10 ? cross / dot : cross > 0 ? maxTurn : cross < 0 ? -maxTurn : 0;
        if (angle > maxTurn) angle = maxTurn;
        else if (angle < -maxTurn) angle = -maxTurn;
        // 描画fpsに依存しない角速度(rad/s)へ直し、体の曲げが震えないよう均す。
        const turn = memory[m + 3] + (angle * inverseDt - memory[m + 3]) * turnBlend;
        memory[m + 3] = turn;
        const pace = speed * motion.bodyLengths; // 1秒に進む体長
        // 曲がりながら泳いだ道筋の、体1つ分の角度。
        bend = (TURN_FOLLOW * turn) / Math.max(pace, 0.5);
        if (bend > motion.flexibility) bend = motion.flexibility;
        else if (bend < -motion.flexibility) bend = -motion.flexibility;
        // 尾が生む推力は、加速と水の抵抗に打ち勝つ分の合計。1で巡航を保つ強さ、0なら惰性。
        // 推力は尾の振れ幅の2乗にほぼ比例するので、平方根で振れ幅へ戻す。
        const acceleration = (speed - Math.sqrt(oldX * oldX + oldY * oldY + oldZ * oldZ)) * inverseDt;
        let thrust = (acceleration / WATER_DRAG + speed) * motion.effort;
        if (thrust < 0) thrust = 0;
        else if (thrust > 4) thrust = 4;
        thrust = memory[m + 5] + (thrust - memory[m + 5]) * thrustBlend;
        memory[m + 5] = thrust;
        const stroke = Math.sqrt(thrust);
        amplitude = TAIL_AMPLITUDE * Math.min(stroke, 1.4);
        // 速いほど速く尾を振る。位相を積算し、速度が変わっても尾の位置を飛ばさない。
        phase = memory[m + 4] + phaseStep * (pace + 0.2) * Math.min(0.2 + stroke, 1);
        if (phase >= FULL_TURN) phase %= FULL_TURN;
        memory[m] = vx;
        memory[m + 1] = vy;
        memory[m + 2] = vz;
        memory[m + 4] = phase;
      }
      drawn[id] = (isNear ? NEAR : FAR) | (swims ? SWIMMING : 0);

      const lane = isNear ? group.near : group.far;
      // モデルが届くまでと、設定変更から再初期化までの間は描かない。
      if (!lane || lane.count >= lane.boids.length) continue;
      lane.boids[lane.count] = i;
      const { data } = lane;
      const w = lane.count * INSTANCE_STRIDE;
      lane.count += 1;
      data[w] = px;
      data[w + 1] = py;
      data[w + 2] = pz;
      data[w + 3] = phase;
      data[w + 4] = orientations[i4];
      data[w + 5] = orientations[i4 + 1];
      data[w + 6] = orientations[i4 + 2];
      data[w + 7] = orientations[i4 + 3];
      data[w + 8] = amplitude;
      data[w + 9] = bend;
      data[w + 10] = species;
      data[w + 11] = ((id * 0.618034) % 1) * 2 - 1;
    }

    for (const lane of lanes) this.endWrite(lane, currentIndex);
  }

  beginWrite(lane, index) {
    lane.count = 0;
    lane.data = lane.buffers[index].array;
  }

  endWrite({ mesh, buffers, count }, index) {
    mesh.count = count;
    mesh.visible = count > 0;
    if (count === 0) return;
    const buffer = buffers[index];
    this.applyBuffer(mesh, buffer);
    buffer.clearUpdateRanges();
    buffer.addUpdateRange(0, count * INSTANCE_STRIDE);
    buffer.needsUpdate = true;
  }

  forEachInstancingMaterial(callback) {
    for (const material of this.instancingMaterials) {
      callback(material);
    }
  }

  /** 尾の動きに使う時刻（秒）。シミュレーションの停止中は進めない。 */
  setSwimTime(time) {
    this.swimTime = time;
  }

  setSwimEnabled(enabled) {
    this.swimEnabled = enabled;
  }

  /**
   * 元マテリアルへ、個体ごとの位置と泳ぐ動きを加えます。
   */
  patchMaterial(material) {
    if (!material || material.userData?.instancingPatched) return;
    material.onBeforeCompile = (shader) => {
      shader.uniforms.uSpeciesLook = this.speciesLook;
      shader.uniforms.uSpeciesSwim = this.speciesSwim;

      shader.vertexShader = shader.vertexShader
        .replace('#include <common>', `#include <common>${SPINE_SHADER}`)
        .replace(
          '#include <instancing_vertex>',
          `#ifdef USE_INSTANCING
#endif
#ifdef USE_INSTANCING_COLOR
  vColor.xyz *= instanceColor.xyz;
#endif`
        )
        .replace(
          '#include <begin_vertex>',
          `#include <begin_vertex>
vec4 spine = spineAt(transformed.z);
transformed = vec3(spine.x + transformed.x * spine.z, transformed.y, spine.y + transformed.x * spine.w);
transformed *= uSpeciesLook[int(instanceSwim.z + 0.5)].w * (1.0 + 0.1 * instanceSwim.w);
transformed = quatTransform(transformed, instanceQuat) + instancePos.xyz;`
        )
        .replace(
          '#include <beginnormal_vertex>',
          // 長さ0の法線は、ひれの印。1枚の板なので向きによらず上からの光で照らす。
          `#include <beginnormal_vertex>
float finSurface = step(dot(normal, normal), 0.01);
vec2 bodyRight = spineAt(position.z).zw;
objectNormal = vec3(objectNormal.x * bodyRight.x - objectNormal.z * bodyRight.y, objectNormal.y, objectNormal.x * bodyRight.y + objectNormal.z * bodyRight.x);
objectNormal = mix(quatTransform(objectNormal, instanceQuat), vec3(0.0, 1.0, 0.0), finSurface);`
        );

      if (material.isMeshStandardMaterial) {
        // イワシの模様は真横から貼った写真なので、真下を向く腹では縞に伸びる。そこだけ銀色へ寄せる。
        shader.vertexShader = shader.vertexShader
          .replace('#include <common>', '#include <common>\nvarying float vBellyFacing;\nvarying vec3 vSpeciesTint;')
          .replace(
            '#include <begin_vertex>',
            '#include <begin_vertex>\nvBellyFacing = -normal.y;\nvSpeciesTint = uSpeciesLook[int(instanceSwim.z + 0.5)].rgb * mix(1.0, 0.3, finSurface) * (1.0 + 0.12 * sin(instanceSwim.w * 37.0));'
          );
        shader.fragmentShader = shader.fragmentShader
          .replace('#include <common>', '#include <common>\nvarying float vBellyFacing;\nvarying vec3 vSpeciesTint;')
          // ひれは裏から見ても同じ明るさにする。
          .replace('#include <normal_fragment_begin>', TWO_SIDED_NORMAL)
          .replace(
            '#include <map_fragment>',
            `#include <map_fragment>
#ifdef SIDE_PHOTO
diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.52, 0.55, 0.58), 0.6 * smoothstep(0.6, 0.95, vBellyFacing));
#endif
diffuseColor.rgb *= vSpeciesTint;`
          );
      }

      if (material.isMeshStandardMaterial && this.sunVariation) {
        applyUnderwaterSunVariationToShader(shader, this.sunVariation);
        applyUnderwaterMediumToShader(shader, this.mediumUniforms);
      }

      material.userData = {
        ...(material.userData || {}),
        instancingPatched: true,
      };
    };

    material.needsUpdate = true;
    this.instancingMaterials.add(material);
  }

  createDepthMaterial(sourceMaterial) {
    const depthMaterial = new THREE.MeshDepthMaterial({
      depthPacking: THREE.RGBADepthPacking,
      alphaTest: sourceMaterial.alphaTest ?? 0,
    });
    depthMaterial.map = sourceMaterial.map ?? null;
    depthMaterial.alphaMap = sourceMaterial.alphaMap ?? null;
    depthMaterial.transparent = sourceMaterial.transparent ?? false;
    this.patchMaterial(depthMaterial);
    return depthMaterial;
  }

  createDistanceMaterial(sourceMaterial) {
    const distanceMaterial = new THREE.MeshDistanceMaterial({
      alphaTest: sourceMaterial.alphaTest ?? 0,
    });
    distanceMaterial.map = sourceMaterial.map ?? null;
    distanceMaterial.alphaMap = sourceMaterial.alphaMap ?? null;
    distanceMaterial.transparent = sourceMaterial.transparent ?? false;
    this.patchMaterial(distanceMaterial);
    return distanceMaterial;
  }

  applyBuffer(mesh, buffer) {
    ['instancePos', 'instanceQuat', 'instanceSwim'].forEach((name, index) => {
      mesh.geometry.setAttribute(name, new THREE.InterleavedBufferAttribute(buffer, 4, index * 4));
    });
  }

  memoryFor(count) {
    if (this.memory?.length !== count * MEMORY_STRIDE) {
      this.memory = new Float32Array(count * MEMORY_STRIDE);
      this.drawn = new Uint8Array(count);
      for (let i = 4; i < this.memory.length; i += MEMORY_STRIDE) {
        this.memory[i] = Math.random() * FULL_TURN;
      }
    }
    return this;
  }

  dispose() {
    for (const { mesh } of this.getLanes()) {
      this.scene?.remove(mesh);
      mesh.geometry.dispose();
      mesh.material.dispose();
      mesh.customDepthMaterial.dispose();
      mesh.customDistanceMaterial.dispose();
      mesh.dispose();
    }
    for (const group of this.groups.values()) group.near = group.far = null;
    this.instancingMaterials.clear();
    this.bufferCursor = 0;
    this.memory = this.drawn = null;
    this.scene = null;
  }
}
