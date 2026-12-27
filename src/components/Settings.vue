<template>
  <div class="settings">
    <details class="species-section" :open="false">
      <summary class="species-header">
        <span class="species-title">{{ settings.species }} ({{ settings.count }}匹)</span>
        <button
          v-if="canRemove"
          class="species-remove"
          type="button"
          @click.stop="emitRemove"
        >削除</button>
      </summary>

      <div class="species-content">
        <div class="setting-row">
          <label :title="settingHelp.species">種族名<br />(Species):</label>
          <span :title="settingHelp.species">{{ settings.species }}</span>
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-count`" :title="settingHelp.count">群れの数(要更新)<br />(Count):</label>
          <input :id="`${idPrefix}-count`"
            type="range"
            v-model.number="countDraft"
            min="0"
            max="50000"
            step="1"
            @change="commitCountFromSlider"
            :title="settingHelp.count"
          />
          <span
            v-if="!editingCount"
            class="editable-value"
            @click="startEditCount"
            :title="settingHelp.count + '（クリックして編集）'"
          >{{ settings.count }}</span>
          <input aria-label="群れの数(要更新)の値"
            v-else
            ref="countInput"
            class="value-input"
            type="number"
            v-model.number="countDraft"
            min="0"
            max="20000"
            step="1"
            @blur="cancelCountEdit"
            @keyup.enter="commitCountFromInput"
            :title="settingHelp.count"
          />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-model`" :title="settingHelp.model">魚の種類<br />(Fish):</label>
          <select :id="`${idPrefix}-model`" v-model="edited.model" :title="settingHelp.model">
            <option v-for="(label, key) in FISH_MODELS" :key="key" :value="key">{{ label }}</option>
          </select>
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-bodyScale`" :title="settingHelp.bodyScale">体の大きさ<br />(Body Scale):</label>
          <input :id="`${idPrefix}-bodyScale`" type="range" v-model.number="edited.bodyScale" min="0.3" max="3" step="0.05" :title="settingHelp.bodyScale" />
          <input aria-label="体の大きさの値" class="value-input" type="number" v-model.number="edited.bodyScale" min="0.1" step="0.05" :title="settingHelp.bodyScale" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-bodyTint`" :title="settingHelp.bodyTint">体の色<br />(Body Tint):</label>
          <input :id="`${idPrefix}-bodyTint`" type="color" v-model="edited.bodyTint" :title="settingHelp.bodyTint" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-cohesion`" :title="settingHelp.cohesion">凝集<br />(Cohesion):</label>
          <input :id="`${idPrefix}-cohesion`" type="range" v-model.number="edited.cohesion" min="0" max="10" step="0.01" :title="settingHelp.cohesion" />
          <span v-if="!editingCohesion" class="editable-value" @click="startEditCohesion" :title="settingHelp.cohesion + '（クリックして編集）'">{{ settings.cohesion }}</span>
          <input aria-label="凝集の値" v-else ref="cohesionInput" class="value-input" type="number" v-model.number="edited.cohesion" min="0" max="40" step="0.01" @blur="stopEditCohesion" @keyup.enter="stopEditCohesion" :title="settingHelp.cohesion" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-cohesionRange`" :title="settingHelp.cohesionRange">凝集範囲<br />(Cohesion Range):</label>
          <input :id="`${idPrefix}-cohesionRange`" type="range" v-model.number="edited.cohesionRange" min="1" max="10" step="0.1" :title="settingHelp.cohesionRange" />
          <span v-if="!editingCohesionRange" class="editable-value" @click="startEditCohesionRange" :title="settingHelp.cohesionRange + '（クリックして編集）'">{{ settings.cohesionRange }}</span>
          <input aria-label="凝集範囲の値" v-else ref="cohesionRangeInput" class="value-input" type="number" v-model.number="edited.cohesionRange" min="1" max="300" step="1" @blur="stopEditCohesionRange" @keyup.enter="stopEditCohesionRange" :title="settingHelp.cohesionRange" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-separation`" :title="settingHelp.separation">分離<br />(Separation):</label>
          <input :id="`${idPrefix}-separation`" type="range" v-model.number="edited.separation" min="0" max="6" step="0.01" :title="settingHelp.separation" />
          <span v-if="!editingSeparation" class="editable-value" @click="startEditSeparation" :title="settingHelp.separation + '（クリックして編集）'">{{ settings.separation }}</span>
          <input aria-label="分離の値" v-else ref="separationInput" class="value-input" type="number" v-model.number="edited.separation" min="0" max="10" step="0.01" @blur="stopEditSeparation" @keyup.enter="stopEditSeparation" :title="settingHelp.separation" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-separationRange`" :title="settingHelp.separationRange">分離範囲<br />(Separation Range):</label>
          <input :id="`${idPrefix}-separationRange`" type="range" v-model.number="edited.separationRange" min="0.1" max="3" step="0.01" :title="settingHelp.separationRange" />
          <span v-if="!editingSeparationRange" class="editable-value" @click="startEditSeparationRange" :title="settingHelp.separationRange + '（クリックして編集）'">{{ settings.separationRange }}</span>
          <input aria-label="分離範囲の値" v-else ref="separationRangeInput" class="value-input" type="number" v-model.number="edited.separationRange" min="0.1" max="10" step="0.1" @blur="stopEditSeparationRange" @keyup.enter="stopEditSeparationRange" :title="settingHelp.separationRange" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-alignment`" :title="settingHelp.alignment">整列<br />(Alignment):</label>
          <input :id="`${idPrefix}-alignment`" type="range" v-model.number="edited.alignment" min="0" max="20" step="0.01" :title="settingHelp.alignment" />
          <span v-if="!editingAlignment" class="editable-value" @click="startEditAlignment" :title="settingHelp.alignment + '（クリックして編集）'">{{ settings.alignment }}</span>
          <input aria-label="整列の値" v-else ref="alignmentInput" class="value-input" type="number" v-model.number="edited.alignment" min="0" max="20" step="0.01" @blur="stopEditAlignment" @keyup.enter="stopEditAlignment" :title="settingHelp.alignment" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-alignmentRange`" :title="settingHelp.alignmentRange">整列範囲<br />(Alignment Range):</label>
          <input :id="`${idPrefix}-alignmentRange`" type="range" v-model.number="edited.alignmentRange" min="0.1" max="3" step="0.1" :title="settingHelp.alignmentRange" />
          <span v-if="!editingAlignmentRange" class="editable-value" @click="startEditAlignmentRange" :title="settingHelp.alignmentRange + '（クリックして編集）'">{{ settings.alignmentRange }}</span>
          <input aria-label="整列範囲の値" v-else ref="alignmentRangeInput" class="value-input" type="number" v-model.number="edited.alignmentRange" min="1" max="100" step="1" @blur="stopEditAlignmentRange" @keyup.enter="stopEditAlignmentRange" :title="settingHelp.alignmentRange" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-predatorAlertRadius`" :title="settingHelp.predatorAlertRadius">逃避開始距離<br />(Predator Alert):</label>
          <input :id="`${idPrefix}-predatorAlertRadius`" type="range" v-model.number="edited.predatorAlertRadius" min="0" max="5" step="0.05" :title="settingHelp.predatorAlertRadius" />
          <span v-if="!editingPredatorAlertRadius" class="editable-value" @click="startEditPredatorAlertRadius" :title="settingHelp.predatorAlertRadius + '（クリックして編集）'">{{ settings.predatorAlertRadius }}</span>
          <input aria-label="逃避開始距離の値" v-else ref="predatorAlertRadiusInput" class="value-input" type="number" v-model.number="edited.predatorAlertRadius" min="0" max="20" step="0.05" @blur="stopEditPredatorAlertRadius" @keyup.enter="stopEditPredatorAlertRadius" :title="settingHelp.predatorAlertRadius" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-schoolCohesion`" :title="settingHelp.schoolCohesion">群れのまとまり<br />(School Cohesion):</label>
          <input :id="`${idPrefix}-schoolCohesion`" type="range" v-model.number="edited.schoolCohesion" min="0" max="20" step="0.1" :title="settingHelp.schoolCohesion" />
          <input aria-label="群れのまとまりの値" class="value-input" type="number" v-model.number="edited.schoolCohesion" min="0" step="0.1" :title="settingHelp.schoolCohesion" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-wander`" :title="settingHelp.wander">向きのゆらぎ<br />(Wander):</label>
          <input :id="`${idPrefix}-wander`" type="range" v-model.number="edited.wander" min="0" max="0.3" step="0.01" :title="settingHelp.wander" />
          <input aria-label="向きのゆらぎの値" class="value-input" type="number" v-model.number="edited.wander" min="0" step="0.01" :title="settingHelp.wander" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-glide`" :title="settingHelp.glide">惰性の緩急<br />(Glide):</label>
          <input :id="`${idPrefix}-glide`" type="range" v-model.number="edited.glide" min="0" max="0.6" step="0.01" :title="settingHelp.glide" />
          <input aria-label="惰性の緩急の値" class="value-input" type="number" v-model.number="edited.glide" min="0" step="0.01" :title="settingHelp.glide" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-swimRange`" :title="settingHelp.swimRange">泳ぐ範囲<br />(Swim Range):</label>
          <input :id="`${idPrefix}-swimRange`" type="range" v-model.number="edited.swimRange" min="0.1" max="1" step="0.05" :title="settingHelp.swimRange" />
          <input aria-label="泳ぐ範囲の値" class="value-input" type="number" v-model.number="edited.swimRange" min="0.1" max="1" step="0.05" :title="settingHelp.swimRange" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-schoolSize`" :title="settingHelp.schoolSize">集まりたい数<br />(School Size):</label>
          <input :id="`${idPrefix}-schoolSize`" class="value-input" type="number" v-model.number="edited.schoolSize" min="1" step="1" :title="settingHelp.schoolSize" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-maxSpeed`" :title="settingHelp.maxSpeed">巡航速度<br />(Cruise Speed):</label>
          <input :id="`${idPrefix}-maxSpeed`" type="range" v-model.number="edited.maxSpeed" min="0.1" max="1.5" step="0.01" :title="settingHelp.maxSpeed" />
          <span v-if="!editingMaxSpeed" class="editable-value" @click="startEditMaxSpeed" :title="settingHelp.maxSpeed + '（クリックして編集）'">{{ settings.maxSpeed }}</span>
          <input aria-label="巡航速度の値" v-else ref="maxSpeedInput" class="value-input" type="number" v-model.number="edited.maxSpeed" min="0.1" max="2" step="0.01" @blur="stopEditMaxSpeed" @keyup.enter="stopEditMaxSpeed" :title="settingHelp.maxSpeed" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-maxTurnAngle`" :title="settingHelp.maxTurnAngle">旋回の速さ<br />(Turn Rate):</label>
          <input :id="`${idPrefix}-maxTurnAngle`" type="range" v-model.number="edited.maxTurnAngle" min="0" max="1" step="0.01" :title="settingHelp.maxTurnAngle" />
          <span v-if="!editingMaxTurnAngle" class="editable-value" @click="startEditMaxTurnAngle" :title="settingHelp.maxTurnAngle + '（クリックして編集）'">{{ settings.maxTurnAngle }}</span>
          <input aria-label="旋回の速さの値" v-else ref="maxTurnAngleInput" class="value-input" type="number" v-model.number="edited.maxTurnAngle" min="0" max="60" step="0.01" @blur="stopEditMaxTurnAngle" @keyup.enter="stopEditMaxTurnAngle" :title="settingHelp.maxTurnAngle" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-maxNeighbors`" :title="settingHelp.maxNeighbors">最大近傍数<br />(Max Neighbors):</label>
          <input :id="`${idPrefix}-maxNeighbors`" type="range" v-model.number="edited.maxNeighbors" min="0" max="32" step="1" :title="settingHelp.maxNeighbors" />
          <span v-if="!editingMaxNeighbors" class="editable-value" @click="startEditMaxNeighbors" :title="settingHelp.maxNeighbors + '（クリックして編集）'">{{ settings.maxNeighbors }}</span>
          <input aria-label="最大近傍数の値" v-else ref="maxNeighborsInput" class="value-input" type="number" v-model.number="edited.maxNeighbors" min="0" max="32" step="1" @blur="stopEditMaxNeighbors" @keyup.enter="stopEditMaxNeighbors" :title="settingHelp.maxNeighbors" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-torqueStrength`" :title="settingHelp.torqueStrength">回転トルク<br />(Turn Torque):</label>
          <input :id="`${idPrefix}-torqueStrength`" type="range" v-model.number="edited.torqueStrength" min="0.5" max="10" step="0.1" :title="settingHelp.torqueStrength" />
          <span v-if="!editingTorqueStrength" class="editable-value" @click="startEditTorqueStrength" :title="settingHelp.torqueStrength + '（クリックして編集）'">{{ settings.torqueStrength }}</span>
          <input aria-label="回転トルクの値" v-else ref="torqueStrengthInput" class="value-input" type="number" v-model.number="edited.torqueStrength" min="0.1" max="30" step="0.1" @blur="stopEditTorqueStrength" @keyup.enter="stopEditTorqueStrength" :title="settingHelp.torqueStrength" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-horizontalTorque`" :title="settingHelp.horizontalTorque">水平化トルク<br />(Horizontal Torque):</label>
          <input :id="`${idPrefix}-horizontalTorque`" type="range" v-model.number="edited.horizontalTorque" min="0.0" max="0.05" step="0.001" :title="settingHelp.horizontalTorque" />
          <span v-if="!editingHorizontalTorque" class="editable-value" @click="startEditHorizontalTorque" :title="settingHelp.horizontalTorque + '（クリックして編集）'">{{ settings.horizontalTorque }}</span>
          <input aria-label="水平化トルクの値" v-else ref="horizontalTorqueInput" class="value-input" type="number" v-model.number="edited.horizontalTorque" min="0.0" max="0.2" step="0.001" @blur="stopEditHorizontalTorque" @keyup.enter="stopEditHorizontalTorque" :title="settingHelp.horizontalTorque" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-lambda`" :title="settingHelp.lambda">速さの戻り<br />(Speed Response):</label>
          <input :id="`${idPrefix}-lambda`" type="range" v-model.number="edited.lambda" min="0.05" max="2" step="0.01" :title="settingHelp.lambda" />
          <span v-if="!editingLambda" class="editable-value" @click="startEditLambda" :title="settingHelp.lambda + '（クリックして編集）'">{{ settings.lambda }}</span>
          <input aria-label="速さの戻りの値" v-else ref="lambdaInput" class="value-input" type="number" v-model.number="edited.lambda" min="0.05" max="5" step="0.01" @blur="stopEditLambda" @keyup.enter="stopEditLambda" :title="settingHelp.lambda" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-tau`" :title="settingHelp.tau">記憶時間<br />(Memory Time):</label>
          <input :id="`${idPrefix}-tau`" type="range" v-model.number="edited.tau" min="0" max="2" step="0.01" :title="settingHelp.tau" />
          <span v-if="!editingTau" class="editable-value" @click="startEditTau" :title="settingHelp.tau + '（クリックして編集）'">{{ settings.tau }}</span>
          <input aria-label="記憶時間の値" v-else ref="tauInput" class="value-input" type="number" v-model.number="edited.tau" min="0" max="5" step="0.01" @blur="stopEditTau" @keyup.enter="stopEditTau" :title="settingHelp.tau" />
        </div>

        <div class="setting-row">
          <label :for="`${idPrefix}-isPredator`" :title="settingHelp.isPredator">捕食者フラグ<br />(Is Predator):</label>
          <input :id="`${idPrefix}-isPredator`" type="checkbox" v-model="edited.isPredator" :title="settingHelp.isPredator" />
          <span :title="settingHelp.isPredator">{{ settings.isPredator }}</span>
        </div>
      </div>
    </details>
  </div>
</template>

<script setup>
import { computed, nextTick, reactive, ref, useId, watch } from 'vue';
import { FISH_MODELS } from '../state/flockDefaults.mjs';

// 親(App.vue)から渡された種族設定オブジェクト。
// 値の変更は edit イベントで親へ伝え、ここでは書き換えない。
const props = defineProps({
  settings: {
    type: Object,
    required: true,
  },
  canRemove: {
    type: Boolean,
    default: true,
  },
});

const emit = defineEmits(['remove', 'edit']);
const idPrefix = useId();

function emitRemove() {
  emit('remove');
}

// 各設定の説明（ユーザ目線）。ホバー時に title として表示する。
// NOTE: 実装詳細ではなく「何が変わるか/どう触るか」を優先して書く。
const settingHelp = {
  species: 'この種族の表示名。',
  count: 'この種族の個体数。増やすほど重くなる。反映にはリセットが必要（要更新）。',
  model: '見た目に使う魚のモデル。',
  bodyScale: 'イワシを1とした体の大きさ。大きいほど仲間との距離も広がる。',
  bodyTint: '体の模様に重ねる色。白で元の色になる。',
  cohesion: '仲間の中心へ寄る強さ。大きいほど群れが固まりやすい。',
  cohesionRange: '凝集を効かせる距離。遠くの仲間まで意識すると大きくまとまりやすい。',
  separation: '近づきすぎたときに離れる強さ。大きいほど衝突しにくく、散りやすい。',
  separationRange: '分離を始める距離。大きいほど早めに距離を取る。',
  alignment: '進行方向を揃える強さ。大きいほど同じ向きに泳ぐ。',
  alignmentRange: '整列を効かせる距離。近い仲間だけを見るか、少し遠くまで見るかが変わる。',
  predatorAlertRadius: '捕食者に反応し始める距離。大きいほど早めに逃げる。',
  schoolCohesion: '群れの端にいる魚が内側へ向く強さ。大きいほど密な玉になり、小さいほどほどけやすい。',
  schoolSize: '周りにこの数の仲間が見えると、それ以上は集まろうとしない。小さいほど小さな群れに分かれ、1でほぼ単独になる。',
  wander: '仲間の影響とは別に、自分から向きを変え続ける大きさ。0にするとまっすぐ進みやすい。',
  glide: '尾を振って加速し、惰性で進む緩急の幅。0にすると休まず尾を振り続ける。',
  swimRange: '遊泳域のうち泳ぎ回る広さ。1で全体を使い、小さいほど種全体の重心が中央に留まる。分かれた群れを1つに集めることはしない。',
  maxSpeed: '平常時に泳ぐ速さの目安。逃避時はこの値に「逃避速度倍率」を掛けた速さまで上がる。',
  maxTurnAngle: '平常時に曲がる速さの上限。泳ぐ速さには影響されない。驚いたときは自動で最大5倍まで上がる。',
  maxNeighbors: '近傍として見る最大数。小さいと局所的、大きいと全体的な動きになる。',
  torqueStrength: '向きの変わり始めと止まりの速さ。小さいほど旋回が尾を引き、大きいほど即座に曲がる。',
  horizontalTorque: '上下方向の傾きを水平へ戻す強さ。',
  lambda: '巡航速度へ戻る速さ。小さいほど驚いたあとの勢いが長く残る。',
  tau: '過去の状態をどれくらい残すか（記憶時間）。大きいほど反応が遅れて滑らかになる。',
  isPredator: 'この種族を捕食者として扱う（他の種族が避ける対象になる）。',
};

// v-model から読み書きする設定値。書き込みは親へ渡す。
const edited = reactive(Object.fromEntries(Object.keys(settingHelp).map((key) => [key, computed({
  get: () => props.settings[key],
  set: (value) => emit('edit', key, value),
})])));

// count は「要更新（リセットで反映）」なので、操作の感触を保ちつつ draft を使う。
const countDraft = ref(props.settings.count);
const editingCount = ref(false);
const countInput = ref(null);

watch(
  () => props.settings.count,
  (newCount) => {
    // 親側から値が変わった場合（リセット等）は、編集していないときだけ同期する。
    if (!editingCount.value) {
      countDraft.value = newCount;
    }
  }
);

function startEditCount() {
  editingCount.value = true;
  countDraft.value = props.settings.count;
  nextTick(() => {
    countInput.value?.focus?.();
  });
}

function commitCountFromSlider() {
  edited.count = countDraft.value;
}

function commitCountFromInput() {
  edited.count = countDraft.value;
  editingCount.value = false;
}

function cancelCountEdit() {
  editingCount.value = false;
  countDraft.value = props.settings.count;
}

// クリック編集の共通ヘルパ。
function startEditNumber(editingFlag, inputRef) {
  editingFlag.value = true;
  nextTick(() => {
    inputRef.value?.focus?.();
  });
}

function stopEditNumber(editingFlag) {
  editingFlag.value = false;
}

const editingCohesion = ref(false);
const cohesionInput = ref(null);
function startEditCohesion() { startEditNumber(editingCohesion, cohesionInput); }
function stopEditCohesion() { stopEditNumber(editingCohesion); }

const editingCohesionRange = ref(false);
const cohesionRangeInput = ref(null);
function startEditCohesionRange() { startEditNumber(editingCohesionRange, cohesionRangeInput); }
function stopEditCohesionRange() { stopEditNumber(editingCohesionRange); }

const editingSeparation = ref(false);
const separationInput = ref(null);
function startEditSeparation() { startEditNumber(editingSeparation, separationInput); }
function stopEditSeparation() { stopEditNumber(editingSeparation); }

const editingSeparationRange = ref(false);
const separationRangeInput = ref(null);
function startEditSeparationRange() { startEditNumber(editingSeparationRange, separationRangeInput); }
function stopEditSeparationRange() { stopEditNumber(editingSeparationRange); }

const editingAlignment = ref(false);
const alignmentInput = ref(null);
function startEditAlignment() { startEditNumber(editingAlignment, alignmentInput); }
function stopEditAlignment() { stopEditNumber(editingAlignment); }

const editingAlignmentRange = ref(false);
const alignmentRangeInput = ref(null);
function startEditAlignmentRange() { startEditNumber(editingAlignmentRange, alignmentRangeInput); }
function stopEditAlignmentRange() { stopEditNumber(editingAlignmentRange); }

const editingPredatorAlertRadius = ref(false);
const predatorAlertRadiusInput = ref(null);
function startEditPredatorAlertRadius() { startEditNumber(editingPredatorAlertRadius, predatorAlertRadiusInput); }
function stopEditPredatorAlertRadius() { stopEditNumber(editingPredatorAlertRadius); }

const editingMaxSpeed = ref(false);
const maxSpeedInput = ref(null);
function startEditMaxSpeed() { startEditNumber(editingMaxSpeed, maxSpeedInput); }
function stopEditMaxSpeed() { stopEditNumber(editingMaxSpeed); }

const editingMaxTurnAngle = ref(false);
const maxTurnAngleInput = ref(null);
function startEditMaxTurnAngle() { startEditNumber(editingMaxTurnAngle, maxTurnAngleInput); }
function stopEditMaxTurnAngle() { stopEditNumber(editingMaxTurnAngle); }

const editingMaxNeighbors = ref(false);
const maxNeighborsInput = ref(null);
function startEditMaxNeighbors() { startEditNumber(editingMaxNeighbors, maxNeighborsInput); }
function stopEditMaxNeighbors() { stopEditNumber(editingMaxNeighbors); }

const editingTorqueStrength = ref(false);
const torqueStrengthInput = ref(null);
function startEditTorqueStrength() { startEditNumber(editingTorqueStrength, torqueStrengthInput); }
function stopEditTorqueStrength() { stopEditNumber(editingTorqueStrength); }

const editingHorizontalTorque = ref(false);
const horizontalTorqueInput = ref(null);
function startEditHorizontalTorque() { startEditNumber(editingHorizontalTorque, horizontalTorqueInput); }
function stopEditHorizontalTorque() { stopEditNumber(editingHorizontalTorque); }

const editingLambda = ref(false);
const lambdaInput = ref(null);
function startEditLambda() { startEditNumber(editingLambda, lambdaInput); }
function stopEditLambda() { stopEditNumber(editingLambda); }

const editingTau = ref(false);
const tauInput = ref(null);
function startEditTau() { startEditNumber(editingTau, tauInput); }
function stopEditTau() { stopEditNumber(editingTau); }
</script>

<style scoped>
.settings {
  pointer-events: auto;
}

.species-section {
  border: 1px solid rgba(255, 255, 255, 0.2);
  border-radius: 5px;
  margin-bottom: 10px;
  background-color: rgba(255, 255, 255, 0.05);
  pointer-events: auto;
  position: relative;
  overflow: visible;
  max-width: 100%;
  width: fit-content;
  min-width: 260px;
}

.species-header {
  padding: 10px;
  font-weight: bold;
  cursor: pointer;
  background-color: rgba(255, 255, 255, 0.1);
  border-radius: 5px 5px 0 0;
  user-select: none;
  pointer-events: auto;
  max-width: 100%;
  width: 100%;
  box-sizing: border-box;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.species-header:hover {
  background-color: rgba(255, 255, 255, 0.15);
}

.species-title {
  flex: 1;
}

.species-remove {
  pointer-events: auto;
  background: #d9534f;
  color: #fff;
  border: none;
  border-radius: 4px;
  padding: 4px 8px;
  font-size: 0.8rem;
  cursor: pointer;
}

.species-remove:hover {
  background: #c9302c;
}

.species-content {
  padding: 10px;
  pointer-events: auto;
  position: relative;
  max-width: 100%;
  width: 100%;
  box-sizing: border-box;
  /*
    設定の説明はブラウザ標準の title ツールチップを使用する。
    パネル内で疑似要素を描画する独自ツールチップは使わない。
  */
  overflow: visible;
}

.setting-row {
  display: flex;
  align-items: center;
  margin-bottom: 8px;
  width: 100%;
  /* ツールチップが行の外にはみ出せるようにする */
  overflow: visible;
}

.setting-row label {
  width: 150px;
  text-align: left;
  margin-right: 10px;
  flex-shrink: 0;
  line-height: 1.3;
}

.setting-row input[type="range"] {
  width: 140px;
  min-width: 100px;
  max-width: 220px;
  margin: 0 10px;
}

.value-input {
  width: 70px;
  padding: 2px 4px;
  border: 1px solid #ccc;
  border-radius: 3px;
  background: transparent;
  color: inherit;
  font-size: inherit;
}

.value-input:focus {
  outline: none;
  border-color: #007bff;
  box-shadow: 0 0 3px rgba(0, 123, 255, 0.3);
}

.editable-value {
  width: 70px;
  padding: 2px 4px;
  border: 1px dashed rgba(255, 255, 255, 0.35);
  border-radius: 3px;
  cursor: pointer;
  text-align: right;
  user-select: none;
}
</style>
