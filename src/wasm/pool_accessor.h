#pragma once
#include "thread_pool.h"
#include "boids_parallel_config.h"

#include <algorithm>
#include <thread>
#ifdef __EMSCRIPTEN__
#include <emscripten/threading.h>
#endif

inline ThreadPool& getThreadPool() {
    static ThreadPool pool(
        std::max(2u, std::thread::hardware_concurrency())); // or 固定値
    return pool;
}

// 1つの処理を手分けする人数の上限。CPUスレッド数に比例させるが、過剰分割は逆効果になる。
inline std::size_t simulationTaskLimit() {
    std::size_t limit = std::min<std::size_t>(
        std::max(1u, std::thread::hardware_concurrency()), 8);
    const std::size_t requested =
        boidsMaxTasksOverride().load(std::memory_order_relaxed);
    if (requested > 0) limit = std::min(limit, requested);
#ifdef __EMSCRIPTEN__
    // main browser thread で Atomics.wait/futex wait すると待ち時間が支配的になりやすい。
    // 8 logical thread環境では8 taskまで使うと描画と競合したため、実測で最良だった
    // 6 taskを上限にしてブラウザ側の余力を残す。
    if (emscripten_is_main_browser_thread()) limit = std::min<std::size_t>(limit, 6);
#endif
    return limit;
}
