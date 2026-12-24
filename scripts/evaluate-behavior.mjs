// 群れの挙動を数値で採点し、必要なら自動で調整値を探索する。
//   node scripts/evaluate-behavior.mjs                      既定値を採点
//   node scripts/evaluate-behavior.mjs species0.alignment=4 一部だけ変えて採点
//   node scripts/evaluate-behavior.mjs --shape=mill          群れの形を選んで採点
//   node scripts/evaluate-behavior.mjs --tune=5 species0.alignment species0.cohesion
//                                                           指定項目を5世代探索
import { execFile } from 'node:child_process';
import { existsSync } from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { bodyLengths, DEFAULT_SPECIES, DEFAULT_TUNING, SCHOOL_SHAPES } from '../src/state/flockDefaults.mjs';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const executable = path.join(root, 'build-native', 'behavior_evaluation.exe');
if (!existsSync(executable)) {
  throw new Error('先に npm run build-native を実行してください');
}

const options = { seeds: 3, seconds: 40, count: 3000, tune: 0 };
const overrides = {};
const tunedKeys = [];
for (const argument of process.argv.slice(2)) {
  const [key, value] = argument.split('=');
  if (key.startsWith('--')) {
    const name = key.slice(2);
    if (name === 'shape') {
      const shape = SCHOOL_SHAPES[value];
      if (!shape) throw new Error(`不明な形: ${value}`);
      for (const [field, v] of Object.entries(shape.species)) overrides[`species0.${field}`] = v;
      for (const [field, v] of Object.entries(shape.tuning)) overrides[`tuning.${field}`] = v;
      continue;
    }
    if (!(name in options) || !Number.isFinite(Number(value))) {
      throw new Error(`不明なオプション: ${argument}`);
    }
    options[name] = Number(value);
  } else if (value === undefined) {
    tunedKeys.push(key);
  } else {
    overrides[key] = Number(value);
  }
}

// 目標範囲。範囲内なら満点、外れるほど 0 へ近づく。[下限, 上限, 0点までの幅, 重み]
const TARGETS = {
  convergence_s: [0, 5, 15, 2], // 起動後すぐ群れになる
  local_order: [0.85, 0.985, 0.25, 1.5], // 揃うが、完全に平行ではない
  straggler_ratio: [0, 0.02, 0.1, 2], // はぐれない
  farthest_max: [0, 34, 20, 2], // 延々と遠くへ行かない
  groups: [1, 6, 4, 1], // 分かれてもよいが、ばらばらにはならない
  group_milling: [0.5, 1, 0.5, 3], // それぞれの群れが自分の中心を回る
  spread_variation: [0.06, 0.4, 0.06, 1], // 群れの形が変わり続ける
  nearest_spacing: [0.2, 0.6, 0.2, 1], // 重ならず、離れすぎない
  speed_variation: [0.15, 0.7, 0.15, 1], // 全員が同じ速さにならない
  speed_burst: [1.8, 4, 0.8, 1.5], // 突発的に加速する個体がいる
  turn_p99: [2.5, 9, 2.5, 1.5], // 鋭く曲がる瞬間がある (rad/s)
  turn_median: [0.1, 1.2, 1, 1], // 普段は震えない
  escape_speed_ratio: [1.7, 4, 0.7, 2], // 捕食者の近くで明確に速い
  predator_clearance: [0.6, 3, 0.6, 1.5], // 捕食者の周りに空間ができる
  alarm_relay_ratio: [0.01, 0.35, 0.01, 1.5], // 見えていない個体へも警戒が伝わる
};

function scoreOf(metrics) {
  let total = 0;
  let weightSum = 0;
  const parts = {};
  for (const [key, [low, high, falloff, weight]] of Object.entries(TARGETS)) {
    let value = metrics[key];
    if (key === 'convergence_s' && value < 0) value = Infinity;
    const miss = Math.max(low - value, value - high, 0);
    parts[key] = Math.max(0, 1 - miss / falloff);
    total += parts[key] * weight;
    weightSum += weight;
  }
  return { total: (100 * total) / weightSum, parts };
}

function argumentsFor(values, seed) {
  const list = [`seed=${seed}`, `seconds=${options.seconds}`];
  DEFAULT_SPECIES.forEach((species, index) => {
    const { species: name, model, bodyTint, bodyScale, speciesId, ...params } = species;
    for (const [key, value] of Object.entries({ ...params, ...bodyLengths(species) })) {
      const count = index === 0 && key === 'count' ? options.count : value;
      list.push(`species${index}.${key}=${Number(count)}`);
    }
  });
  for (const [key, value] of Object.entries(DEFAULT_TUNING)) {
    list.push(`tuning.${key}=${value}`);
  }
  for (const [key, value] of Object.entries(values)) list.push(`${key}=${value}`);
  return list;
}

// 描画や他作業の余力を残すため、論理コアを2つ空けて並列実行する。
const slots = Math.max(1, os.cpus().length - 2);
let running = 0;
const waiting = [];
async function simulate(values, seed) {
  if (running >= slots) await new Promise((resolve) => waiting.push(resolve));
  running += 1;
  try {
    return await new Promise((resolve, reject) => {
      execFile(executable, argumentsFor(values, seed), (error, stdout, stderr) =>
        error ? reject(new Error(stderr || error.message)) : resolve(JSON.parse(stdout)));
    });
  } finally {
    running -= 1;
    waiting.shift()?.();
  }
}

async function evaluate(values) {
  const runs = await Promise.all(
    Array.from({ length: options.seeds }, (_, index) => simulate(values, index + 1)),
  );
  const scores = runs.map(scoreOf);
  return {
    values,
    runs,
    scores,
    total: scores.reduce((sum, score) => sum + score.total, 0) / scores.length,
  };
}

function report(result) {
  const average = (list) => list.reduce((sum, value) => sum + value, 0) / list.length;
  console.log(`score ${result.total.toFixed(1)} / 100  ${JSON.stringify(result.values)}`);
  for (const key of Object.keys(TARGETS)) {
    const values = result.runs.map((run) => run[key].toFixed(3).padStart(8)).join(' ');
    const part = average(result.scores.map((score) => score.parts[key]));
    console.log(`${key.padEnd(23)} ${values}  ${(part * 100).toFixed(0).padStart(4)}%`);
  }
  for (const key of DESCRIPTIONS) {
    console.log(`${key.padEnd(23)} ${result.runs.map((run) => run[key].toFixed(3).padStart(8)).join(' ')}`);
  }
}

// 形の違いを示すだけで、良し悪しは採点しない。
const DESCRIPTIONS = ['milling', 'polarization', 'largest_share', 'spread_mean', 'centroid_distance_max', 'mill_time', 'travel_time', 'travel_distance', 'mixed_ratio'];

function currentValue(key) {
  if (key in overrides) return overrides[key];
  const [owner, field] = key.split('.');
  const source = owner === 'tuning' ? DEFAULT_TUNING : DEFAULT_SPECIES[Number(owner.slice(7))];
  const value = Number(source?.[field]);
  if (!(value > 0)) throw new Error(`探索には正の初期値が必要です: ${key}`);
  return value;
}

let best = await evaluate(overrides);
report(best);
if (options.tune > 0) {
  // 固定列の乱数で、同じ指定なら同じ探索をする。
  let state = 1;
  const random = () => {
    state = (Math.imul(state, 1664525) + 1013904223) >>> 0;
    return state / 4294967296;
  };
  let width = 0.5;
  for (let generation = 1; generation <= options.tune; generation += 1) {
    const candidates = Array.from({ length: 6 }, () => {
      const next = { ...best.values };
      for (const key of tunedKeys) {
        const base = next[key] ?? currentValue(key);
        next[key] = Number((base * Math.exp((random() * 2 - 1) * width)).toPrecision(3));
      }
      return next;
    });
    const results = await Promise.all(candidates.map(evaluate));
    const winner = results.reduce((a, b) => (a.total >= b.total ? a : b));
    if (winner.total > best.total) best = winner;
    else width *= 0.6;
    console.log(`generation ${generation}: best ${best.total.toFixed(1)}`);
  }
  report(best);
}
