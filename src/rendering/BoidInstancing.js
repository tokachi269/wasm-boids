import * as THREE from 'three';
import { applyUnderwaterSunVariationToShader } from './UnderwaterSunVariation.js';
import { fishModelOf } from '../state/flockDefaults.mjs';

const FULL_TURN = Math.PI * 2;
const TWO_SIDED_NORMAL = THREE.ShaderChunk.normal_fragment_begin
  .replace('gl_FrontFacing ? 1.0 : - 1.0', '1.0');
// GPU へ送る1匹分の並び: 位置(3) 尾の位相(1) 向き(4) 速さ・曲がり・尾を振るか・種番号(4)
const INSTANCE_STRIDE = 12;
// 次のフレームまで覚えておく1匹分の並び: 速度(3) 曲がり(1) 尾の位相(1) 描いた組(1、0=未設定 1=近 2=遠)
const MEMORY_STRIDE = 6;
const MAX_SPECIES = 16; // シェーダーへ渡す種ごとの見た目の上限

/**
 * Boid のインスタンシング描画管理クラス。
 * 魚のモデルごとに近距離用と遠距離用のメッシュを持ち、三重バッファで更新し、尾びれアニメ用の uniform を注入します。
 */
export class BoidInstancing {
  constructor({
    tailAnimation,
    sunVariation,
    tripleBufferSize = 3,       // インスタンス更新に用いるバッファ数（遅延許容量）
    lodNearDistanceSq = 4,       // ハイポリ表示に切り替える距離²（約2m）
    lodMidDistanceSq = 25,       // LOD メッシュ＋アニメを行う距離²（約5m）
    forceLowLod = false,         // 狭い画面では距離に関係なくローポリを使う
  } = {}) {
    this.tailAnimation = tailAnimation;
    this.sunVariation = sunVariation;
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
    this.previousTailTime = 0;

    // 種番号で引く見た目。xyz=模様へ掛ける色、w=モデルの倍率
    this.speciesLook = {
      value: Array.from({ length: MAX_SPECIES }, () => new THREE.Vector4(1, 1, 1, 1)),
    };
    this.speciesGroups = [];
    this.speciesTailRate = new Float32Array(MAX_SPECIES).fill(1);
  }

  /** 種ごとの大きさ・色・モデルを反映する。個体数やモデルの変更後は init が必要。 */
  setSpecies(speciesList) {
    const tint = new THREE.Color();
    this.groups.clear();
    this.speciesGroups = speciesList.slice(0, MAX_SPECIES).map((species, index) => {
      const scale = species.bodyScale ?? 1;
      tint.set(species.bodyTint ?? '#ffffff');
      this.speciesLook.value[index].set(tint.r, tint.g, tint.b, scale);
      // 体が長いほどゆっくり尾を振る。
      this.speciesTailRate[index] = 1 / Math.sqrt(scale);
      const model = fishModelOf(species);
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
    const groups = new Map(this.groups);
    this.dispose();
    this.groups = groups;
    this.scene = scene;
    for (const name of groups.keys()) this.createGroupMeshes(name);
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
    const geometry = source.geometry.clone();
    this.ensureBodyCoordAttribute(geometry);
    const mesh = new THREE.InstancedMesh(geometry, material, capacity);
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

    const tailUniforms = this.tailAnimation.uniforms;
    const tailEnabled = tailUniforms.uTailEnable.value > 0.5;
    const memory = this.memoryFor(count);
    const lanes = this.getLanes();
    for (const lane of lanes) this.beginWrite(lane, currentIndex);

    const { x: camX, y: camY, z: camZ } = cameraPosition;
    const { speciesGroups, speciesTailRate } = this;
    // 大きい魚は遠くでも大きく見えるので、体長に比例した距離で切り替える。
    const nearSq = speciesGroups.map((_, id) =>
      this.forceLowLod ? 0 : this.lodNearDistanceSq * this.speciesLook.value[id].w ** 2);
    // 個体数が多いときは、遠い魚の尾を動かさない。
    const midSq = speciesGroups.map((_, id) =>
      count >= 30000 ? 0 : this.lodMidDistanceSq * this.speciesLook.value[id].w ** 2);
    // 停止中に近距離用から遠距離用へ落とさない。
    const keepNear = preserveLod && !this.forceLowLod;

    const tailTime = tailUniforms.uTailTime.value;
    // 停止中は0。タブ復帰などの大きな飛びで尾が暴れないよう上限を置く。
    const tailDt = Math.min(Math.max(tailTime - this.previousTailTime, 0), 0.1);
    this.previousTailTime = tailTime;
    const phaseStep = tailDt * tailUniforms.uTailFrequency.value;
    const turnBlend = 1 - Math.exp(-tailDt * 10);
    const maxTurn = 6 * tailDt; // 1フレームで曲げに使う向きの変化の上限 (rad)
    const inverseDt = tailDt > 0 ? 1 / tailDt : 0;

    for (let i = 0; i < count; i++) {
      const i3 = i * 3;
      const i4 = i * 4;
      const m = stableIds[i] * MEMORY_STRIDE;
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
      const isNear = distSq < nearSq[species] || (keepNear && memory[m + 5] !== 2);
      memory[m + 5] = isNear ? 1 : 2;

      const vx = velocities[i3];
      const vy = velocities[i3 + 1];
      const vz = velocities[i3 + 2];
      let speed = 0;
      let turn = 0;
      let drive = 0;
      if (tailEnabled && (isNear || distSq < midSq[species])) {
        drive = 1;
        speed = Math.sqrt(vx * vx + vy * vy + vz * vz);
        // 前フレームからの水平の向きの変化。1フレーム分は小さいので角度を正接で近似する。
        const oldX = memory[m];
        const oldY = memory[m + 1];
        const oldZ = memory[m + 2];
        const cross = oldZ * vx - oldX * vz;
        const dot = oldX * vx + oldY * vy + oldZ * vz;
        let angle = dot > 1e-10 ? cross / dot : cross > 0 ? maxTurn : cross < 0 ? -maxTurn : 0;
        if (angle > maxTurn) angle = maxTurn;
        else if (angle < -maxTurn) angle = -maxTurn;
        // 描画fpsに依存しない角速度(rad/s)へ直し、体の曲げが震えないよう均す。
        turn = memory[m + 3] + (angle * inverseDt - memory[m + 3]) * turnBlend;
        memory[m + 3] = turn;
        // 速いほど速く尾を振る。位相を積算し、速度が変わっても尾の位置を飛ばさない。
        const phase = memory[m + 4] + phaseStep * speciesTailRate[species] * (0.4 + 2 * speed);
        memory[m + 4] = phase < FULL_TURN ? phase : phase % FULL_TURN;
      }
      memory[m] = vx;
      memory[m + 1] = vy;
      memory[m + 2] = vz;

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
      data[w + 3] = memory[m + 4];
      data[w + 4] = orientations[i4];
      data[w + 5] = orientations[i4 + 1];
      data[w + 6] = orientations[i4 + 2];
      data[w + 7] = orientations[i4 + 3];
      data[w + 8] = speed;
      data[w + 9] = turn;
      data[w + 10] = drive;
      data[w + 11] = species;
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

  setTailUniformTime(time) {
    if (!this.tailAnimation?.uniforms) return;
    if (this.tailAnimation.uniforms.uTailTime) {
      this.tailAnimation.uniforms.uTailTime.value = time;
    }
  }

  /**
   * 元マテリアルへ尾びれアニメ用 uniform と頂点シェーダ拡張を差し込みます。
   */
  patchMaterial(material) {
    if (!material || material.userData?.instancingPatched) return;
    const uniforms = this.tailAnimation?.uniforms;
    if (!uniforms) {
      console.warn('BoidInstancing.patchMaterial: tailAnimation.uniforms が未設定です');
    }

    material.onBeforeCompile = (shader) => {
      if (uniforms) {
        // 元シェーダーへ尾びれアニメ用の uniform を全て注入
        Object.entries(uniforms).forEach(([key, uniform]) => {
          shader.uniforms[key] = uniform;
        });
      }

      shader.uniforms.uSpeciesLook = this.speciesLook;

      shader.vertexShader = shader.vertexShader
        .replace(
          '#include <common>',
          `#include <common>\nattribute vec4 instancePos;\nattribute vec4 instanceQuat;\nattribute float aBodyCoord;\nattribute vec4 instanceTailParams;\nuniform vec4 uSpeciesLook[${MAX_SPECIES}];\nuniform float uTailAmplitude;\nuniform float uTailPhaseStride;\nuniform float uTailTurnStrength;\nuniform float uTailSpeedScale;\nuniform vec3 uTailRight;\nuniform vec3 uTailForward;\nuniform vec3 uTailUp;\nuniform float uTailEnable;\nvec3 quatTransform(vec3 v, vec4 q) {\n  vec3 t = 2.0 * cross(q.xyz, v);\n  return v + q.w * t + cross(q.xyz, t);\n}`
        )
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
          `#include <begin_vertex>\nvec4 tailParams = instanceTailParams;\nif (uTailEnable > 0.5) {\n  float driveRaw = tailParams.z;\n  if (driveRaw > 0.01) {\n    float drive = clamp(driveRaw, 0.0, 1.0);\n    vec3 originalPos = transformed;\n    vec3 right = normalize(uTailRight);\n    vec3 forward = normalize(uTailForward);\n    vec3 up = normalize(uTailUp);\n\n    float localX = dot(originalPos, right);\n    float localY = dot(originalPos, forward);\n    float localZ = dot(originalPos, up);\n\n    float bodyCoord = clamp(aBodyCoord, 0.0, 1.0);\n    float tailWeight = smoothstep(0.1, 0.9, bodyCoord);\n    float speedFactor = clamp(tailParams.x * uTailSpeedScale, 0.0, 2.0);\n\n    float phase = instancePos.w;\n    float wavePhase = phase - bodyCoord * uTailPhaseStride;\n    float wag = sin(wavePhase) * uTailAmplitude * drive;\n    float turnOffset = tailParams.y * uTailTurnStrength * drive;\n    float motion = wag * (0.4 + 0.6 * speedFactor) + turnOffset;\n\n    float bendStrength = mix(0.05, 1.0, tailWeight);\n\n    float bendAngle = motion * bendStrength;\n    float s = sin(bendAngle);\n    float c = cos(bendAngle);\n    float rotX = localX * c - localY * s;\n    float rotY = localX * s + localY * c;\n\n    rotX += motion * 0.2 * bendStrength;\n\n    vec3 rotated = right * rotX + forward * rotY + up * localZ;\n    transformed = rotated;\n  }\n}\ntransformed *= uSpeciesLook[int(instanceTailParams.w + 0.5)].w;\ntransformed = quatTransform(transformed, instanceQuat) + instancePos.xyz;`
        )
        .replace(
          '#include <beginnormal_vertex>',
          // 長さ0の法線は、ひれの印。1枚の板なので向きによらず上からの光で照らす。
          '#include <beginnormal_vertex>\nfloat finSurface = step(dot(normal, normal), 0.01);\nobjectNormal = mix(quatTransform(objectNormal, instanceQuat), vec3(0.0, 1.0, 0.0), finSurface);'
        );

      if (material.isMeshStandardMaterial) {
        // イワシの模様は真横から貼った写真なので、真下を向く腹では縞に伸びる。そこだけ銀色へ寄せる。
        shader.vertexShader = shader.vertexShader
          .replace('#include <common>', '#include <common>\nvarying float vBellyFacing;\nvarying vec3 vSpeciesTint;')
          .replace(
            '#include <begin_vertex>',
            '#include <begin_vertex>\nvBellyFacing = -normal.y;\nvSpeciesTint = uSpeciesLook[int(instanceTailParams.w + 0.5)].rgb * mix(1.0, 0.3, finSurface);'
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
    ['instancePos', 'instanceQuat', 'instanceTailParams'].forEach((name, index) => {
      mesh.geometry.setAttribute(name, new THREE.InterleavedBufferAttribute(buffer, 4, index * 4));
    });
  }

  memoryFor(count) {
    if (this.memory?.length !== count * MEMORY_STRIDE) {
      this.memory = new Float32Array(count * MEMORY_STRIDE);
      for (let i = 4; i < this.memory.length; i += MEMORY_STRIDE) {
        this.memory[i] = Math.random() * FULL_TURN;
      }
    }
    return this.memory;
  }

  ensureBodyCoordAttribute(geometry) {
    if (geometry.getAttribute('aBodyCoord')) return;
    const position = geometry.getAttribute('position');
    if (!position) return;

    const count = position.count;
    const array = position.array;
    let minX = Infinity;
    let minY = Infinity;
    let minZ = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;
    let maxZ = -Infinity;

    for (let i = 0; i < count; i++) {
      const ix = i * 3;
      const x = array[ix];
      const y = array[ix + 1];
      const z = array[ix + 2];
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
      if (z < minZ) minZ = z;
      if (z > maxZ) maxZ = z;
    }

    const rangeX = maxX - minX;
    const rangeY = maxY - minY;
    const rangeZ = maxZ - minZ;

    let axis = 'z';
    let min = minZ;
    let range = rangeZ;
    if (rangeX > rangeY && rangeX > rangeZ) {
      axis = 'x';
      min = minX;
      range = rangeX;
    } else if (rangeY > rangeZ) {
      axis = 'y';
      min = minY;
      range = rangeY;
    }

    const bodyCoord = new Float32Array(count);
    const denom = range > 0 ? range : 1;
    for (let i = 0; i < count; i++) {
      const ix = i * 3;
      const value = axis === 'x' ? array[ix] : axis === 'y' ? array[ix + 1] : array[ix + 2];
      // 頭が+方向のモデルなので、頭を0、尾を1にする。
      bodyCoord[i] = 1 - (value - min) / denom;
    }

    // 魚体長に沿った 0-1 の指標を埋め込むことで尾びれアニメの重み付けを制御
    geometry.setAttribute('aBodyCoord', new THREE.BufferAttribute(bodyCoord, 1));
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
    this.memory = null;
    this.scene = null;
  }
}
