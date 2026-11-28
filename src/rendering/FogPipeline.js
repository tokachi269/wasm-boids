import * as THREE from 'three';
import { EffectComposer } from 'three/examples/jsm/postprocessing/EffectComposer.js';
import { RenderPass } from 'three/examples/jsm/postprocessing/RenderPass.js';
import { SSAOPass } from 'three/examples/jsm/postprocessing/SSAOPass.js';
import { UnrealBloomPass } from 'three/examples/jsm/postprocessing/UnrealBloomPass.js';
import { ShaderPass } from 'three/examples/jsm/postprocessing/ShaderPass.js';
import { OutputPass } from 'three/examples/jsm/postprocessing/OutputPass.js';
import {
  UNDERWATER_MEDIUM_GLSL,
  buildUnderwaterMediumDefaults,
  createUnderwaterMediumUniforms,
  updateUnderwaterMediumUniforms,
} from './UnderwaterMedium.js';

/**
 * フォグやポストプロセスのセットアップを担当。
 * Three.js の EffectComposer をまとめて初期化し、フォグ用シェーダーへ
 * 深度テクスチャを受け渡す責務を持ちます。
 */
export class FogPipeline {
  constructor(fogConfig, options = {}) {
    this.config = fogConfig;
    this.enableEnhancedEffects = options.enableEnhancedEffects !== false;
    this.composer = null;
    this.heightFogPass = null;
    this.heightFogRenderTarget = null;
    this.renderer = null;
    this.scene = null;
    this.camera = null;

    // ポストプロセスはフル解像度だと GPU のフラグメント負荷が支配的になりやすい。
    // 見た目（Fog/SSAO/Bloom）を維持しつつ負荷を落とすため、内部レンダーターゲットを縮小して回す。
    this.internalScale = Number(options.internalScale) || 0.75;
  }

  /** HeightFog 用の ShaderPass を返します。 */
  get heightFog() {
    return this.heightFogPass;
  }

  /**
   * レンダラ・シーン・カメラからポストプロセスチェーンを初期化。
   * レンダリング結果 + 深度テクスチャを HeightFogShader に渡します。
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

    // 深度テクスチャ付きのターゲットを確保し、fog パスへ共有する
    const rtOptions = {
      depthBuffer: true,
      stencilBuffer: false,
      type: THREE.HalfFloatType,
    };
    this.heightFogRenderTarget = new THREE.WebGLRenderTarget(scaledWidth, scaledHeight, rtOptions);
    // Fog は深度の「線形復元」に必要な精度があれば良い。
    // Float 深度は帯域/互換性の面で重くなりやすいので、整数深度を優先する。
    this.heightFogRenderTarget.depthTexture = new THREE.DepthTexture(scaledWidth, scaledHeight, THREE.UnsignedIntType);
    this.heightFogRenderTarget.depthTexture.format = THREE.DepthFormat;
    this.heightFogRenderTarget.depthTexture.type = THREE.UnsignedIntType;
    this.heightFogRenderTarget.depthTexture.needsUpdate = true;

    this.composer = new EffectComposer(renderer, this.heightFogRenderTarget);

    // ベースとなるレンダリング結果を取得
    const renderPass = new RenderPass(scene, camera);
    this.composer.addPass(renderPass);

    if (this.enableEnhancedEffects) {
      // SSAO と Bloom は追加レンダーターゲットを使うため、低負荷モードではまとめて外す。
      const ssaoPass = new SSAOPass(scene, camera, scaledWidth, scaledHeight);
      ssaoPass.kernelRadius = 5;
      ssaoPass.minDistance = 0.01;
      ssaoPass.maxDistance = 0.3;
      this.composer.addPass(ssaoPass);
    }

    const shader = createHeightFogShader(this.config);
    this.heightFogPass = new ShaderPass(shader);
    // 深度テクスチャを毎フレーム差し替え、霧の密度を距離で制御
    const originalRender = this.heightFogPass.render.bind(this.heightFogPass);
    this.heightFogPass.render = (passRenderer, writeBuffer, readBuffer, deltaTime, maskActive) => {
      if (this.heightFogPass.uniforms.tDepth) {
        const depthTexture = readBuffer?.depthTexture ?? this.heightFogRenderTarget?.depthTexture ?? null;
        if (depthTexture) {
          this.heightFogPass.uniforms.tDepth.value = depthTexture;
        }
      }
      originalRender(passRenderer, writeBuffer, readBuffer, deltaTime, maskActive);
    };
    this.heightFogPass.uniforms.tDepth.value = this.heightFogRenderTarget.depthTexture;

    applyFogConfigToUniforms(this.heightFogPass.uniforms, this.config);

    const material = this.heightFogPass.material;
    if (material) {
      material.depthTest = false;
      material.depthWrite = false;
      material.transparent = false;
      material.blending = THREE.NoBlending;
      // 色空間変換と tone mapping は末尾の OutputPass に集約する。
      material.toneMapped = false;
      material.needsUpdate = true;
    }

    this.composer.addPass(this.heightFogPass);

    if (this.enableEnhancedEffects) {
      // Bloom は水中媒質を通過した後の高輝度成分へ掛ける。
      const bloomPass = new UnrealBloomPass(
        new THREE.Vector2(scaledWidth, scaledHeight),
        0.5,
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
    this.heightFogRenderTarget?.setSize(scaledWidth, scaledHeight);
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

  /** カメラ行列やパラメータをフォグシェーダーへ転送。 */
  updateCameraUniforms(camera) {
    const pass = this.heightFogPass;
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

  /** フォグ設定を更新し、シェーダーのユニフォームへ反映。 */
  updateConfig(nextConfig = {}) {
    this.config = { ...this.config, ...nextConfig };
    if (!this.heightFogPass) {
      return;
    }
    applyFogConfigToUniforms(this.heightFogPass.uniforms, this.config);
  }

  /** リソース解放。 */
  dispose() {
    this.heightFogPass = null;
    this.composer?.dispose?.();
    this.composer = null;
    this.heightFogRenderTarget?.dispose?.();
    this.heightFogRenderTarget = null;
    this.renderer = null;
    this.scene = null;
    this.camera = null;
  }
}

/** 画面全体へ海中の媒質を掛けるポストプロセス用シェーダー定義。 */
export function createHeightFogShader(config = {}) {
  const finalConfig = { ...buildUnderwaterMediumDefaults(), ...config };

  return {
    uniforms: {
      tDiffuse: { value: null },
      tDepth: { value: null },
      projectionMatrixInverse: { value: new THREE.Matrix4() },
      cameraMatrixWorld: { value: new THREE.Matrix4() },
      // composer内は露出もtone mappingも未適用の線形色で、
      // 最後のOutputPassがまとめて掛ける。ここで露出を先取りしない。
      ...createUnderwaterMediumUniforms(finalConfig),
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

    void main() {
      vec4 baseColor = texture2D(tDiffuse, vUv);
      float depth = texture2D(tDepth, vUv).x;

      // 天球は媒質の届く距離より外に置いた背景そのもの。
      // ここへ更に散乱光を足すと同じ光を二度数えることになる。
      if (depth >= 1.0) {
        gl_FragColor = baseColor;
        return;
      }

      vec2 ndc = vUv * 2.0 - 1.0;
      vec4 viewPos = projectionMatrixInverse * vec4(ndc, depth * 2.0 - 1.0, 1.0);
      viewPos /= max(viewPos.w, 1e-5);

      float viewDistance = length(viewPos.xyz);
      vec3 ray = mat3(cameraMatrixWorld) * (viewPos.xyz / max(viewDistance, 1e-5));
      float eyeHeight = cameraMatrixWorld[3][1] - uMediumSurfaceLevel;

      gl_FragColor = vec4(
        underwaterMedium(baseColor.rgb, ray, viewDistance, eyeHeight),
        baseColor.a
      );
    }
  `,
  };
}

function createDitheredOutputPass() {
  const outputPass = new OutputPass();
  const shader = outputPass.material.fragmentShader;

  outputPass.material.fragmentShader = shader
    .replace(
      'varying vec2 vUv;',
      `varying vec2 vUv;

float outputDither(vec2 pixel) {
  return fract(sin(dot(pixel, vec2(12.9898, 78.233))) * 43758.5453);
}`,
    )
    .replace(
      /\n\s*}\s*$/,
      `
  // tone mappingとsRGB変換の後、表示用8bitへ丸める直前にディザを加える。
  gl_FragColor.rgb += vec3((outputDither(gl_FragCoord.xy) - 0.5) / 255.0);
}`,
    );
  outputPass.material.needsUpdate = true;
  return outputPass;
}

export const HeightFogShader = createHeightFogShader();

function applyFogConfigToUniforms(uniforms, config = {}) {
  updateUnderwaterMediumUniforms(uniforms, {
    ...buildUnderwaterMediumDefaults(),
    ...config,
  });
}
