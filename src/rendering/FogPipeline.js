import * as THREE from 'three';
import { EffectComposer } from 'three/examples/jsm/postprocessing/EffectComposer.js';
import { RenderPass } from 'three/examples/jsm/postprocessing/RenderPass.js';
import { UnrealBloomPass } from 'three/examples/jsm/postprocessing/UnrealBloomPass.js';
import { ShaderPass } from 'three/examples/jsm/postprocessing/ShaderPass.js';
import { OutputPass } from 'three/examples/jsm/postprocessing/OutputPass.js';
import { SUN_SHAFTS_GLSL } from './OceanBackdrop.js';
import { UNDERWATER_MEDIUM_GLSL } from './UnderwaterMedium.js';

/**
 * ポストプロセスのセットアップを担当。
 * Three.js の EffectComposer をまとめて初期化し、光の筋のシェーダーへ
 * 深度テクスチャを受け渡す責務を持ちます。
 */
export class FogPipeline {
  constructor(options = {}) {
    this.enableEnhancedEffects = options.enableEnhancedEffects !== false;
    this.waterUniforms = options.waterUniforms ?? {}; // 媒質と、光の筋を作る水面の波
    this.samples = options.samples ?? 0; // 細い魚の縁をなめらかにするMSAA
    this.composer = null;
    this.sunShaftsPass = null;
    this.sceneRenderTarget = null;
    this.renderer = null;
    this.scene = null;
    this.camera = null;

    // ポストプロセスはフル解像度だと GPU のフラグメント負荷が支配的になりやすい。
    // 見た目（Fog/Bloom）を維持しつつ負荷を落とすため、内部レンダーターゲットを縮小して回す。
    this.internalScale = Number(options.internalScale) || 0.75;
  }

  /**
   * レンダラ・シーン・カメラからポストプロセスチェーンを初期化。
   * レンダリング結果 + 深度テクスチャを光の筋のパスに渡します。
   */
  init(renderer, scene, camera, width, height) {
    if (!renderer || !scene || !camera) {
      console.warn('FogPipeline.init: renderer / scene / camera が未設定です');
      return;
    }

    this.dispose();

    this.renderer = renderer;
    this.scene = scene;
    this.camera = camera;

    const scale = Math.max(0.25, Math.min(Number(this.internalScale) || 1.0, 1.0));
    const scaledWidth = Math.max(1, Math.floor(width * scale));
    const scaledHeight = Math.max(1, Math.floor(height * scale));

    // 深度テクスチャ付きのターゲットを確保し、光の筋のパスへ共有する
    const rtOptions = {
      depthBuffer: true,
      stencilBuffer: false,
      type: THREE.HalfFloatType,
      samples: this.samples,
    };
    this.sceneRenderTarget = new THREE.WebGLRenderTarget(scaledWidth, scaledHeight, rtOptions);
    // 光の筋は深度の「線形復元」に必要な精度があれば良い。
    // Float 深度は帯域/互換性の面で重くなりやすいので、整数深度を優先する。
    this.sceneRenderTarget.depthTexture = new THREE.DepthTexture(scaledWidth, scaledHeight, THREE.UnsignedIntType);
    this.sceneRenderTarget.depthTexture.format = THREE.DepthFormat;
    this.sceneRenderTarget.depthTexture.type = THREE.UnsignedIntType;
    this.sceneRenderTarget.depthTexture.needsUpdate = true;

    this.composer = new EffectComposer(renderer, this.sceneRenderTarget);
    // 物を描くのはrenderTarget2だけ。後段の全画面passには多重サンプルを持たせない。
    this.composer.renderTarget1.samples = 0;

    // ベースとなるレンダリング結果を取得
    const renderPass = new RenderPass(scene, camera);
    this.composer.addPass(renderPass);

    this.sunShaftsPass = new ShaderPass(SUN_SHAFTS_SHADER);
    // ShaderPassは描画先のtextureを複製できないので、波は後から共有する。
    Object.assign(this.sunShaftsPass.uniforms, this.waterUniforms);
    // 深度テクスチャを毎フレーム差し替え、物の手前にある水の厚さを得る。
    const originalRender = this.sunShaftsPass.render.bind(this.sunShaftsPass);
    this.sunShaftsPass.render = (passRenderer, writeBuffer, readBuffer, deltaTime, maskActive) => {
      if (this.sunShaftsPass.uniforms.tDepth) {
        const depthTexture = readBuffer?.depthTexture ?? this.sceneRenderTarget?.depthTexture ?? null;
        if (depthTexture) {
          this.sunShaftsPass.uniforms.tDepth.value = depthTexture;
        }
      }
      originalRender(passRenderer, writeBuffer, readBuffer, deltaTime, maskActive);
    };
    this.sunShaftsPass.uniforms.tDepth.value = this.sceneRenderTarget.depthTexture;

    const material = this.sunShaftsPass.material;
    if (material) {
      material.depthTest = false;
      material.depthWrite = false;
      material.transparent = false;
      material.blending = THREE.NoBlending;
      // 色空間変換と tone mapping は末尾の OutputPass に集約する。
      material.toneMapped = false;
      material.needsUpdate = true;
    }

    this.composer.addPass(this.sunShaftsPass);

    if (this.enableEnhancedEffects) {
      // 追加レンダーターゲットを使うため、低負荷モードでは外す。
      // Bloom は水中媒質を通過した後の高輝度成分へ掛ける。
      const bloomPass = new UnrealBloomPass(
        new THREE.Vector2(scaledWidth, scaledHeight),
        0.15,
        0.2,
        0.85
      );
      this.composer.addPass(bloomPass);
    }

    this.composer.addPass(createDitheredOutputPass());
  }

  /** ウィンドウリサイズ時に呼び出してバッファサイズを調整。 */
  resize(width, height) {
    if (!this.composer) {
      return;
    }
    const scale = Math.max(0.25, Math.min(Number(this.internalScale) || 1.0, 1.0));
    const scaledWidth = Math.max(1, Math.floor(width * scale));
    const scaledHeight = Math.max(1, Math.floor(height * scale));
    this.composer.setSize(scaledWidth, scaledHeight);
    this.sceneRenderTarget?.setSize(scaledWidth, scaledHeight);
  }

  /** composer を使ってレンダリングするヘルパー。 */
  render(delta) {
    if (!this.composer) {
      return;
    }

    this.composer.render(delta);
  }

  /** composer が準備できているか確認。 */
  isReady() {
    return !!this.composer;
  }

  /** カメラ行列を光の筋のシェーダーへ転送。 */
  updateCameraUniforms(camera) {
    const pass = this.sunShaftsPass;
    const targetCamera = camera || this.camera;
    if (!pass || !targetCamera) {
      return;
    }
    const { uniforms } = pass;

    if (uniforms.projectionMatrixInverse?.value) {
      uniforms.projectionMatrixInverse.value.copy(targetCamera.projectionMatrixInverse);
    }
    if (uniforms.cameraMatrixWorld?.value) {
      uniforms.cameraMatrixWorld.value.copy(targetCamera.matrixWorld);
    }
  }

  /** リソース解放。 */
  dispose() {
    this.sunShaftsPass = null;
    this.composer?.dispose?.();
    this.composer = null;
    this.sceneRenderTarget?.dispose?.();
    this.sceneRenderTarget = null;
    this.renderer = null;
    this.scene = null;
    this.camera = null;
  }
}

/**
 * 物の手前の水に差す光の筋。物の色と霞はmaterialが塗り終えているので、
 * 視線に積もった散乱光のむらだけを足す。無限遠では天球の筋と一致する。
 */
const SUN_SHAFTS_SHADER = {
  uniforms: {
    tDiffuse: { value: null },
    tDepth: { value: null },
    projectionMatrixInverse: { value: new THREE.Matrix4() },
    cameraMatrixWorld: { value: new THREE.Matrix4() },
  },
  vertexShader: /* glsl */`
    varying vec2 vUv;
    void main() {
      vUv = uv;
      gl_Position = vec4(position.xy, 0.0, 1.0);
    }
  `,
  fragmentShader: /* glsl */`
    precision highp float;
    varying vec2 vUv;

    uniform sampler2D tDiffuse;
    uniform sampler2D tDepth;
    uniform mat4 projectionMatrixInverse;
    uniform mat4 cameraMatrixWorld;

${UNDERWATER_MEDIUM_GLSL}
${SUN_SHAFTS_GLSL}

    void main() {
      gl_FragColor = texture2D(tDiffuse, vUv);
      float depth = texture2D(tDepth, vUv).x;
      if (depth >= 1.0) return; // 天球は自分で筋を描いている。

      vec4 viewPos = projectionMatrixInverse * vec4(vec3(vUv, depth) * 2.0 - 1.0, 1.0);
      viewPos /= max(viewPos.w, 1e-5);
      float viewDistance = length(viewPos.xyz);
      vec3 ray = mat3(cameraMatrixWorld) * (viewPos.xyz / max(viewDistance, 1e-5));
      vec3 eye = cameraMatrixWorld[3].xyz;
      gl_FragColor.rgb += underwaterVeil(ray, eye.y, viewDistance)
        * clamp(sunShafts(eye, ray), -.4, 1.2);
    }
  `,
};

function createDitheredOutputPass() {
  const outputPass = new OutputPass();
  const shader = outputPass.material.fragmentShader;
  const mainEnd = shader.lastIndexOf('}');

  outputPass.material.fragmentShader = `${shader.slice(0, mainEnd)
    .replace(
      'varying vec2 vUv;',
      `varying vec2 vUv;

float outputDither(vec2 pixel) {
  return fract(sin(dot(pixel, vec2(12.9898, 78.233))) * 43758.5453);
}`,
    )}
  // tone mappingとsRGB変換の後、表示用8bitへ丸める直前にディザを加える。
  gl_FragColor.rgb += vec3((outputDither(gl_FragCoord.xy) - 0.5) / 255.0);
}`;
  outputPass.material.needsUpdate = true;
  return outputPass;
}
