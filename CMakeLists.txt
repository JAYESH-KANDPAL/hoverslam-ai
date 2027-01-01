cmake_minimum_required(VERSION 3.20)
project(hoverslam_ai VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(HOVERSLAM_BUILD_GUI "Build OpenGL/ImGui desktop viewer" OFF)
option(HOVERSLAM_BUILD_PYTHON "Build pybind11 RL environment module" OFF)

# Header-only deterministic C++20 physics + 15-state ES-EKF + MPC core
add_library(hoverslam_core INTERFACE)
target_include_directories(hoverslam_core INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
if(MSVC)
    target_compile_options(hoverslam_core INTERFACE /W4 /O2 /fp:precise)
else()
    target_compile_options(hoverslam_core INTERFACE -Wall -Wextra -Wpedantic -O3 -fno-fast-math)
endif()

# Zero-allocation benchmark & Monte Carlo verifier
add_executable(hoverslam_bench src/bench.cpp)
target_link_libraries(hoverslam_bench PRIVATE hoverslam_core)

# Standalone nanosecond latency + 1,000-flight CEP50/CEP95 benchmark
add_executable(bench_physics benchmarks/bench_physics.cpp)
target_link_libraries(bench_physics PRIVATE hoverslam_core)

# Desktop runner (headless fallback or OpenGL 3.3 + ImGui)
add_executable(hoverslam_app src/main.cpp)
target_link_libraries(hoverslam_app PRIVATE hoverslam_core)

if(HOVERSLAM_BUILD_GUI)
    find_package(OpenGL REQUIRED)
    find_package(glfw3 REQUIRED)
    find_package(imgui REQUIRED)
    target_compile_definitions(hoverslam_app PRIVATE HOVERSLAM_HAS_GUI=1)
    target_link_libraries(hoverslam_app PRIVATE OpenGL::GL glfw imgui::imgui)
endif()

if(HOVERSLAM_BUILD_PYTHON)
    find_package(pybind11 REQUIRED)
    pybind11_add_module(hoverslam_rl python/bindings.cpp)
    target_link_libraries(hoverslam_rl PRIVATE hoverslam_core)
endif()

# Emscripten WebAssembly build support:
# emcmake cmake -B build_wasm && cmake --build build_wasm
if(EMSCRIPTEN)
    set_target_properties(hoverslam_app PROPERTIES SUFFIX ".html")
endif()
