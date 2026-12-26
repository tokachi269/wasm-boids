// 配布元の魚モデルを、このサイトで使う軽い1ファイルへ変換する。
//   node scripts/pack-fish-model.mjs <元の *_lo.glb> public/models/<名前>.glb
// 配布元 (CC0 1.0): https://cda-social.github.io/aquarium/models-gallery.html
// Python と Pillow・NumPy が要る。
import { execFileSync } from 'node:child_process';
import { readFileSync, writeFileSync } from 'node:fs';
import { MeshoptSimplifier } from 'meshoptimizer';

const FAR_TRIANGLES = 200;
// イワシのモデルと同じ全長・頭の位置にそろえる。向きは +Z が前。
const LENGTH = 0.4853;
const HEAD = 0.151;
const FIN_KINDS = [1, 4]; // 元モデルの _FIN 属性: 1=体の中心線のひれ、4=胸びれ
const COMPONENTS = { SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4 };
const ARRAYS = { 5123: Uint16Array, 5125: Uint32Array, 5126: Float32Array };

const [sourcePath, outputPath] = process.argv.slice(2);
if (!sourcePath || !outputPath) throw new Error('使い方: pack-fish-model.mjs <元.glb> <出力.glb>');

const source = readFileSync(sourcePath);
const jsonLength = source.readUInt32LE(12);
const gltf = JSON.parse(source.subarray(20, 20 + jsonLength));
const binary = source.subarray(28 + jsonLength);
const bytesOf = ({ byteOffset = 0, byteLength }) => binary.subarray(byteOffset, byteOffset + byteLength);

function read(index) {
  const { bufferView, componentType, count, type, byteOffset = 0 } = gltf.accessors[index];
  const view = gltf.bufferViews[bufferView];
  if (view.byteStride) throw new Error('交互に並んだ頂点データには対応していない');
  const Type = ARRAYS[componentType];
  const start = byteOffset;
  const length = count * COMPONENTS[type] * Type.BYTES_PER_ELEMENT;
  return new Type(Uint8Array.from(bytesOf(view).subarray(start, start + length)).buffer);
}

const primitive = gltf.meshes[0].primitives[0];
const position = read(primitive.attributes.POSITION);
const normal = read(primitive.attributes.NORMAL);
const uv = read(primitive.attributes.TEXCOORD_0);
const fin = read(primitive.attributes._FIN);
const nearIndices = Uint32Array.from(read(primitive.indices));
const vertexCount = position.length / 3;

let tailX = Infinity;
let headX = -Infinity;
for (let i = 0; i < position.length; i += 3) {
  tailX = Math.min(tailX, position[i]);
  headX = Math.max(headX, position[i]);
}
const scale = LENGTH / (headX - tailX);
const positions = new Float32Array(vertexCount * 3);
const normals = new Float32Array(vertexCount * 3);
const similarity = new Float32Array(vertexCount * 5); // 間引くときに保ちたい模様と丸み
for (let v = 0; v < vertexCount; v += 1) {
  const i = v * 3;
  positions.set([-position[i + 2] * scale, position[i + 1] * scale, (position[i] - headX) * scale + HEAD], i);
  // 長さ0の法線は、シェーダーがひれを見分ける印。
  if (!FIN_KINDS.includes(Math.round(fin[i]))) normals.set([-normal[i + 2], normal[i + 1], normal[i]], i);
  similarity.set([uv[v * 2], uv[v * 2 + 1], ...normal.subarray(i, i + 3).map((n) => n * 0.2)], v * 5);
}

await MeshoptSimplifier.ready;
const [farIndices] = MeshoptSimplifier.simplifyWithAttributes(
  nearIndices, positions, 3, similarity, 5, [0.5, 0.5, 1, 1, 1], null, FAR_TRIANGLES * 3, 0.08);

const chunks = [];
const bufferViews = [];
const accessors = [];
let size = 0;
function append(bytes, extra) {
  bufferViews.push({ buffer: 0, byteOffset: size, byteLength: bytes.length, ...extra });
  const padded = Buffer.concat([bytes, Buffer.alloc((4 - (bytes.length % 4)) % 4)]);
  chunks.push(padded);
  size += padded.length;
  return bufferViews.length - 1;
}
function accessor(array, componentType, type, count, extra, view) {
  const bytes = Buffer.from(array.buffer);
  accessors.push({ bufferView: append(bytes, view), componentType, type, count, ...extra });
  return accessors.length - 1;
}

function mesh(name, indices) {
  const used = [...new Set(indices)];
  const order = new Map(used.map((v, k) => [v, k]));
  const quantize = (Type, width, stride, values, max) => {
    const out = new Type(used.length * stride);
    used.forEach((v, k) => {
      for (let a = 0; a < width; a += 1) out[k * stride + a] = Math.round(values[v * width + a] * max);
    });
    return out;
  };
  const p = quantize(Int16Array, 3, 4, positions, 32767);
  const column = (a) => used.map((_, k) => p[k * 4 + a]);
  const bounds = {
    normalized: true,
    min: [0, 1, 2].map((a) => Math.min(...column(a))),
    max: [0, 1, 2].map((a) => Math.max(...column(a))),
  };
  const vertex = (byteStride) => ({ target: 34962, byteStride });
  return {
    name,
    primitives: [{
      attributes: {
        POSITION: accessor(p, 5122, 'VEC3', used.length, bounds, vertex(8)),
        NORMAL: accessor(quantize(Int8Array, 3, 4, normals, 127), 5120, 'VEC3', used.length, { normalized: true }, vertex(4)),
        TEXCOORD_0: accessor(quantize(Uint16Array, 2, 2, uv, 65535), 5123, 'VEC2', used.length, { normalized: true }, vertex(4)),
      },
      indices: accessor(Uint16Array.from(indices, (v) => order.get(v)), 5123, 'SCALAR', indices.length, {}, { target: 34963 }),
      material: 0,
    }],
  };
}

const meshes = [mesh('near', nearIndices), mesh('far', farIndices)];
// 開発者が手元で動かす変換なので、PATHにあるpythonを使う。
const texture = execFileSync('python', [new URL('pack-fish-texture.py', import.meta.url).pathname.replace(/^\/(?=\w:)/, '')], { // NOSONAR
  input: bytesOf(gltf.bufferViews[gltf.images[0].bufferView]),
});
const image = append(texture);
const extensions = ['KHR_mesh_quantization', 'EXT_texture_webp'];
let json = Buffer.from(JSON.stringify({
  asset: { version: '2.0', copyright: 'CC0 1.0 https://cda-social.github.io/aquarium/' },
  extensionsUsed: extensions,
  extensionsRequired: extensions,
  scene: 0,
  scenes: [{ nodes: [0, 1] }],
  nodes: meshes.map(({ name }, index) => ({ name, mesh: index })),
  meshes,
  accessors,
  bufferViews,
  buffers: [{ byteLength: size }],
  images: [{ bufferView: image, mimeType: 'image/webp' }],
  samplers: [{ wrapS: 33071, wrapT: 33071 }],
  textures: [{ sampler: 0, extensions: { EXT_texture_webp: { source: 0 } } }],
  materials: [{ alphaMode: 'MASK', doubleSided: true, pbrMetallicRoughness: { baseColorTexture: { index: 0 }, metallicFactor: 0 } }],
}));
json = Buffer.concat([json, Buffer.alloc((4 - (json.length % 4)) % 4, ' ')]);
const word = (value) => {
  const bytes = Buffer.alloc(4);
  bytes.writeUInt32LE(value);
  return bytes;
};
const output = Buffer.concat([
  Buffer.from('glTF'), word(2), word(28 + json.length + size),
  word(json.length), Buffer.from('JSON'), json,
  word(size), Buffer.from('BIN\0'), ...chunks,
]);
writeFileSync(outputPath, output);
console.log(`${outputPath}: 近距離 ${nearIndices.length / 3}、遠距離 ${farIndices.length / 3} 三角形、${output.length} bytes`);
