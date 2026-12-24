# CMakeの最低バージョンを指定
cmake_minimum_required(VERSION 3.20)

# プロジェクト名と使用する言語を指定
project(wasm_boids LANGUAGES CXX)

option(BOIDS_NATIVE_PROFILE "Emit native profiling symbols without disabling Release optimizations" OFF)
option(BOIDS_INTERACTION_DIAGNOSTICS "Count interaction paths in native diagnostic builds" OFF)

# Emscriptenを使用するための設定
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# WASM成果物の出力先ディレクトリ（dev/prod切替可能）
set(WASM_RUNTIME_OUTPUT_DIR "${CMAKE_SOURCE_DIR}/src/wasm/build" CACHE PATH "Output directory for generated WebAssembly artifacts")
get_filename_component(WASM_RUNTIME_OUTPUT_DIR "${WASM_RUNTIME_OUTPUT_DIR}" ABSOLUTE BASE_DIR "${CMAKE_SOURCE_DIR}")
file(MAKE_DIRECTORY "${WASM_RUNTIME_OUTPUT_DIR}")

# ビルドタイプを設定
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug)
endif()

# emcc用のコンパイルオプションを設定
set(EMCC_COMPILE_FLAGS
    "-O0"          # 最大最適化
    "-g"
    "-pthread" # スレッドを有効化
    "-msimd128" # SIMDを有効化（必要に応じて）
    "-matomics" # Atomicsを有効化
    "-mbulk-memory" # Bulk Memoryを有効化
)

# emcc用のリリース（Release）向けコンパイルオプション
set(EMCC_COMPILE_FLAGS_RELEASE
    "-O3"          # 最大最適化
    "-DNDEBUG"     # assert 無効化
    "-msimd128"
    "-matomics"
    "-mbulk-memory"
)

# emcc用のリンクオプションを設定
set(EMCC_LINK_FLAGS
    "-sWASM=1"
    "-sEXPORT_ES6=1"
    "-sMODULARIZE=1"
    "-sEXPORT_NAME=createBoidsModule"
    "-sENVIRONMENT=web,worker,node"
    "-sALLOW_MEMORY_GROWTH=1"
    "-sEXPORTED_FUNCTIONS=['_main','_boidUnitMappingPtr','_speciesIdsPtr','_stableIdsPtr','_syncReadToWriteBuffers','_oriPtr','_setSpeciesParams','_setFlockSize','_update','_build','_posPtr','_velPtr','_boidCount','_stepSimulation','_currentFirstBoidX','_unitSimpleDensityPtr','_unitSimpleDensityCount','_speciesEnvelopesPtr','_speciesEnvelopesCount','_setBehaviorInspectorIndex','_behaviorInspectorPtr','_behaviorInspectorCount','_resetPhaseTimings','_phaseTimingMs','_phaseTimingCalls','_parallelTimingValue','_configureBenchmarkDiagnostics','_beginLocalitySample','_endLocalitySample','_localityValue','_malloc','_free']"
    "-sEXPORTED_RUNTIME_METHODS=['ccall','cwrap','HEAPF32','HEAP32','HEAPU8']"
    "--bind"
    "-pthread" # スレッドを有効化
    "-sUSE_PTHREADS=1" # POSIXスレッドを有効化
    "-sPROXY_TO_PTHREAD=1" # main関数をスレッドに移動
    "-sPTHREAD_POOL_SIZE=navigator.hardwareConcurrency" # CPUコア数に基づくスレッドプールサイズ
    "-msimd128" # SIMDを有効化（必要に応じて）
    "-matomics" # Atomicsを有効化
    "-mbulk-memory" # Bulk Memoryを有効化
    "-sINCOMING_MODULE_JS_API=['locateFile']"
    "-sINITIAL_MEMORY=67108864" # 初期メモリサイズ（64MB）
    "-sMAXIMUM_MEMORY=2147483648"   # 最大メモリサイズ（2GB）
    "-sALLOW_MEMORY_GROWTH=1"   # メモリの動的拡張を許可
    "-sSTACK_SIZE=2097152" # スタックサイズを1MBに設定
    "-sEXCEPTION_CATCHING_ALLOWED=['*']"
    "-sASSERTIONS=1"
    "-gsource-map"
    "--profiling-funcs"
    "--source-map-base=/static/js/"
)

# emcc用のリリース（Release）向けリンクオプション
set(EMCC_LINK_FLAGS_RELEASE
    "-sWASM=1"
    "-sEXPORT_ES6=1"
    "-sMODULARIZE=1"
    "-sEXPORT_NAME=createBoidsModule"
    "-sENVIRONMENT=web,worker,node"
    "-sALLOW_MEMORY_GROWTH=1"
    "-sEXPORTED_FUNCTIONS=['_main','_boidUnitMappingPtr','_speciesIdsPtr','_stableIdsPtr','_syncReadToWriteBuffers','_oriPtr','_setSpeciesParams','_setFlockSize','_update','_build','_posPtr','_velPtr','_boidCount','_stepSimulation','_currentFirstBoidX','_unitSimpleDensityPtr','_unitSimpleDensityCount','_speciesEnvelopesPtr','_speciesEnvelopesCount','_setBehaviorInspectorIndex','_behaviorInspectorPtr','_behaviorInspectorCount','_resetPhaseTimings','_phaseTimingMs','_phaseTimingCalls','_parallelTimingValue','_configureBenchmarkDiagnostics','_beginLocalitySample','_endLocalitySample','_localityValue','_malloc','_free']"
    "-sEXPORTED_RUNTIME_METHODS=['ccall','cwrap','HEAPF32','HEAP32','HEAPU8']"
    "--bind"
    "-pthread"
    "-sUSE_PTHREADS=1"
    "-sPROXY_TO_PTHREAD=1"
    "-sPTHREAD_POOL_SIZE=navigator.hardwareConcurrency"
    "-msimd128"
    "-matomics"
    "-mbulk-memory"
	"-sINCOMING_MODULE_JS_API=['locateFile']"
    "-sINITIAL_MEMORY=33554432"
    "-sMAXIMUM_MEMORY=2147483648"
	"-sALLOW_MEMORY_GROWTH=1"
    "-O3"
    "-sASSERTIONS=1"
)


set(BOIDS_THIRDPARTY_INCLUDE_HINTS
    "$ENV{VCPKG_ROOT}/installed/x64-windows/include"
    "$ENV{VCPKG_INSTALLATION_ROOT}/installed/x64-windows/include"
    "${CMAKE_SOURCE_DIR}/third_party/include"
    "D:/GitHub/vcpkg/installed/x64-windows/include"
)

find_path(GLM_INCLUDE_DIR glm/glm.hpp HINTS ${BOIDS_THIRDPARTY_INCLUDE_HINTS} NO_CMAKE_FIND_ROOT_PATH REQUIRED)
find_path(BOOST_ALIGN_INCLUDE_DIR boost/align/aligned_allocator.hpp HINTS ${BOIDS_THIRDPARTY_INCLUDE_HINTS} NO_CMAKE_FIND_ROOT_PATH REQUIRED)

# 共通ソース（C++ライブラリ本体）
set(BOIDS_CORE_SOURCES
    src/wasm/boid_factory.cpp
    src/wasm/boid_unit.cpp
    src/wasm/boids_simulation.cpp
    src/wasm/boids_world.cpp
    src/wasm/boid_tree_spatial_index.cpp
    src/wasm/steering_environment.cpp
    src/wasm/simulation_tuning.cpp
)

add_library(boids_core STATIC
    ${BOIDS_CORE_SOURCES}
)

if(BOIDS_INTERACTION_DIAGNOSTICS AND NOT CMAKE_SYSTEM_NAME STREQUAL "Emscripten")
    target_compile_definitions(boids_core PUBLIC BOIDS_INTERACTION_DIAGNOSTICS=1)
endif()

target_compile_features(boids_core PUBLIC cxx_std_20)

target_include_directories(boids_core
    PUBLIC
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src/wasm
)

target_include_directories(boids_core SYSTEM
    PUBLIC
        ${GLM_INCLUDE_DIR}
        ${BOOST_ALIGN_INCLUDE_DIR}
)

if (CMAKE_SYSTEM_NAME STREQUAL "Emscripten")
    target_compile_options(boids_core PRIVATE
        $<$<CONFIG:Debug>:${EMCC_COMPILE_FLAGS}>
        $<$<CONFIG:Release>:${EMCC_COMPILE_FLAGS_RELEASE}>
    )

    add_executable(wasm_boids
        src/wasm/entry.cpp
        src/wasm/main.cpp
        src/wasm/wasm_bindings.cpp
    )

    target_link_libraries(wasm_boids PRIVATE boids_core)

    set_target_properties(wasm_boids PROPERTIES
        OUTPUT_NAME "wasm_boids"
        SUFFIX ".js"
        RUNTIME_OUTPUT_DIRECTORY "${WASM_RUNTIME_OUTPUT_DIR}"
    )

    target_compile_options(wasm_boids PRIVATE
        $<$<CONFIG:Debug>:${EMCC_COMPILE_FLAGS}>
        $<$<CONFIG:Release>:${EMCC_COMPILE_FLAGS_RELEASE}>
    )

    # Thread pooling handled in source; no compile-time toggle required

    target_link_options(wasm_boids PRIVATE
        $<$<CONFIG:Debug>:${EMCC_LINK_FLAGS}>
        $<$<CONFIG:Release>:${EMCC_LINK_FLAGS_RELEASE}>
    )
else()
    target_compile_options(boids_core PRIVATE
        $<$<CXX_COMPILER_ID:MSVC>:/W4 /permissive->
        $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic>
    )

    if(BOIDS_NATIVE_PROFILE AND MSVC)
        target_compile_options(boids_core PRIVATE /Zi)
    endif()

    add_executable(wasm_boids_native
        src/wasm/entry.cpp
        src/wasm/main.cpp
        src/wasm/native_simulation.cpp
    )

    target_link_libraries(wasm_boids_native PRIVATE boids_core)

    target_compile_definitions(wasm_boids_native PRIVATE
        $<$<CONFIG:Debug>:DEBUG>
    )

    target_compile_options(wasm_boids_native PRIVATE
        $<$<CXX_COMPILER_ID:MSVC>:/W4 /permissive->
        $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic>
    )

    if(BOIDS_NATIVE_PROFILE AND MSVC)
        target_compile_options(wasm_boids_native PRIVATE /Zi)
        target_link_options(wasm_boids_native PRIVATE /DEBUG:FULL)
    endif()

    set_target_properties(wasm_boids_native PROPERTIES
        OUTPUT_NAME "wasm_boids_native"
    )

    add_executable(behavior_evaluation tools/behavior_evaluation.cpp)
    target_link_libraries(behavior_evaluation PRIVATE boids_core)

    find_package(Threads REQUIRED)
    target_link_libraries(boids_core PUBLIC Threads::Threads)

    include(CTest)
    if(BUILD_TESTING)
        add_executable(steering_environment_test
            tests/steering_environment_test.cpp
        )
        target_link_libraries(steering_environment_test PRIVATE boids_core)
        add_test(NAME steering_environment COMMAND steering_environment_test)
    endif()
endif()
