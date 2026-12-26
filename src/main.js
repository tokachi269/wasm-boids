import { createApp } from 'vue';
import App from './App.vue';

// SharedArrayBuffer を利用するため COOP/COEP が成立する固定パスから wasm をロードする
const publicBase = (process.env.BASE_URL || '/').replace(/\/*$/, '/');
const wasmPublicBase = `${publicBase}static/js`;
const wasmJsUrl = `${wasmPublicBase}/wasm_boids.js`;
const wasmBinaryUrl = `${wasmPublicBase}/wasm_boids.wasm`;
const isolationReloadCountKey = 'wasmBoidsIsolationReloadCount';
// coi-serviceworker.js 自身の再読み込みと重なると1回では足りないことがある。
const MAX_ISOLATION_RELOADS = 3;

async function ensureCrossOriginIsolation() {
    if (window.crossOriginIsolated) {
        window.sessionStorage.removeItem(isolationReloadCountKey);
        return true;
    }

    if (!window.isSecureContext || !('serviceWorker' in navigator)) {
        throw new Error('SharedArrayBuffer requires a secure, cross-origin-isolated context.');
    }

    const registration = await navigator.serviceWorker.ready;
    if (!registration.active) {
        throw new Error('The COOP/COEP service worker did not become active.');
    }

    const reloadCount = Number(window.sessionStorage.getItem(isolationReloadCountKey));
    if (reloadCount >= MAX_ISOLATION_RELOADS) {
        window.sessionStorage.removeItem(isolationReloadCountKey);
        throw new Error('Cross-origin isolation was not established after reloading.');
    }

    // 有効になった Service Worker は、次に読み込むページから必ず効く。
    window.sessionStorage.setItem(isolationReloadCountKey, String(reloadCount + 1));
    window.location.reload();
    return false;
}

async function bootstrap() {
    try {
        if (!(await ensureCrossOriginIsolation())) {
            return;
        }

        const BoidsModule = await import(/* webpackIgnore: true */ wasmJsUrl);
        if (!BoidsModule?.default) {
            throw new Error(`WASM module loader not found at: ${wasmJsUrl}`);
        }

        const Module = await BoidsModule.default({
            locateFile: (path) => (path.endsWith('.wasm') ? wasmBinaryUrl : path),
        });

        // デバッグ確認用にグローバルへ公開しつつ初期化ログを出力
        if (typeof window !== 'undefined') {
            window.wasmModule = Module;
        }
        console.log('Wasm module initialized:', Module);

        const app = createApp(App);
        app.provide('wasmModule', Module);
        app.mount('#app');
    } catch (error) {
        console.error('Failed to initialise WASM module:', error);
    }
}

void bootstrap(); // 失敗はbootstrap内で記録する
