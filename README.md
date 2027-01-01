<div align="center">

# HOVERSLAM AI

**Deterministic 6-DOF Propulsive Rocket Landing Engine · 15-State ES-EKF · ZEM/ZEV Optimal Guidance**  
*Zero heap allocations on the 500 Hz hot path. Built from scratch in C++20 + Three.js / Custom GLSL.*

[![C++20 CI](https://github.com/JAYESH-KANDPAL/hoverslam-ai/actions/workflows/ci.yml/badge.svg)](https://github.com/JAYESH-KANDPAL/hoverslam-ai/actions/workflows/ci.yml)
[![Live 3D Sim](https://img.shields.io/badge/LIVE_3D_SIM-LAUNCH-38bdf8?style=flat-square&logo=webgl)](https://jayesh-kandpal.github.io/hoverslam-ai/)
[![Zero Alloc](https://img.shields.io/badge/HOT_PATH_ALLOCS-0_BYTES-22c55e?style=flat-square)](benchmarks/bench_physics.cpp)

[**Launch Full-Bleed Live 3D Simulation →**](https://jayesh-kandpal.github.io/hoverslam-ai/)

</div>

---

## Architecture

```mermaid
flowchart LR
    A["6-DOF RK4 Plant<br/>(Quaternions · Tsiolkovsky · 4 Grid Fins)"] --> B["Noisy Sensor Suite<br/>(500 Hz IMU · 10 Hz GPS · 50 Hz Radar)"]
    B --> C["15-State ES-EKF<br/>(Joseph-Form Covariance Update)"]
    C --> D["ZEM/ZEV Convex Guidance<br/>(Suicide-Burn Trigger + Authority Split)"]
    D -->|"Throttle · TVC Gimbal · Grid Fins"| A
```

- **Zero External Physics Engines:** No Box2D, Bullet, Eigen, or Unity. Every matrix operation, quaternion integrator, Gauss-Jordan solver, and Kalman update lives in fixed-size stack-allocated C++20 headers (`include/hoverslam/`).
- **Zero Heap Allocations:** Verified continuously in CI by overriding global `operator new` inside the 500 Hz closed-loop simulation step (`benchmarks/bench_physics.cpp`).
- **Kavan-Style Live 3D Physics Visualization (`docs/`):** Full-bleed `100vw × 100vh` Three.js WebGL scene with custom GLSL Mach shock-diamond exhaust plumes, cyan grid-fin aero force arrows, amber TVC thrust vector, magenta wind-shear streamlines, a swelling **3σ ES-EKF uncertainty ellipsoid** during the mid-flight GPS blackout (`600m → 250m`), and borderless live-substituting differential equations.

---

## Differential Equations Implemented From Scratch

### 1. Quaternion Rigid-Body Kinematics (`physics.hpp`)
Unit Hamilton quaternion attitude integration via 4th-order Runge-Kutta (RK4) with dynamic variable-mass inertia tensor $I(m)$:

$$\dot{\mathbf{q}} = \frac{1}{2}\,\mathbf{q} \otimes \begin{bmatrix} 0 \\ \boldsymbol{\omega} \end{bmatrix}, \qquad I(m)\dot{\boldsymbol{\omega}} = \boldsymbol{\tau}_{\text{TVC}} + \boldsymbol{\tau}_{\text{fins}} + \boldsymbol{\tau}_{\text{damp}} - \boldsymbol{\omega} \times (I(m)\boldsymbol{\omega})$$

### 2. Tsiolkovsky Variable-Mass Propellant Burn (`physics.hpp`)
Mass depletes continuously with engine thrust, updating instantaneous acceleration, CoM, and remaining $\Delta v$:

$$\dot{m} = -\frac{\|T\|}{I_{sp}\,g_0}, \qquad \Delta v_{\text{rem}} = I_{sp}\,g_0 \ln\!\left(\frac{m_{\text{dry}} + m_{\text{fuel}}}{m_{\text{dry}}}\right)$$

### 3. 15-State Error-State Extended Kalman Filter (`ekf.hpp`)
Error state vector $\delta \mathbf{x} = [\delta\mathbf{p},\; \delta\mathbf{v},\; \delta\boldsymbol{\theta},\; \delta\mathbf{b}_a,\; \delta\mathbf{b}_g]^T \in \mathbb{R}^{15}$ fused with Joseph-form covariance update for guaranteed symmetry and positive semi-definiteness:

$$\mathbf{K} = \mathbf{P}\mathbf{H}^T(\mathbf{H}\mathbf{P}\mathbf{H}^T + \mathbf{R})^{-1}, \qquad \mathbf{P} \leftarrow (\mathbf{I} - \mathbf{K}\mathbf{H})\mathbf{P}(\mathbf{I} - \mathbf{K}\mathbf{H})^T + \mathbf{K}\mathbf{R}\mathbf{K}^T$$

### 4. ZEM / ZEV Optimal Terminal Guidance (`mpc.hpp`)
Analytical suicide-burn trigger coupled with Zero-Effort-Miss / Zero-Effort-Velocity optimal feedback and a 10-step receding-horizon quadratic cost evaluation:

$$\mathbf{a}_{\text{cmd}} = \frac{6\,\mathbf{ZEM}}{t_{go}^2} - \frac{2\,\mathbf{ZEV}}{t_{go}}, \qquad z_{\text{burn}} = \frac{v_z^2}{2 a_{\text{net}}} + z_{\text{margin}}$$

---

## Benchmarks & Determinism

Run locally or inspect the live GitHub Actions output from `benchmarks/bench_physics.cpp` (compiled with `-O3 -Wall -Wextra -Wpedantic -fno-fast-math`):

| Guarantee | Target / Implementation |
| :--- | :--- |
| Hot-Path Heap Allocations | **0 allocs** (enforced via global `operator new` trap) |
| Integrator | Fixed-timestep 500 Hz (`dt = 2 ms`) 6-DOF RK4 |
| Linear Algebra | Stack-only `Mat<15,15>` with partial-pivoting Gauss-Jordan |
| PRNG Determinism | Seeded `xorshift64*` + Box-Muller Gaussian noise |
| Monte Carlo Suite | 1,000 seeded flights with `600m → 250m` GPS blackout (CEP50/CEP95) |

---

## Build & Run

```bash
# 1. Headless C++20 engine + nanosecond zero-allocation benchmark (1,000 flights)
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/bench_physics
./build/hoverslam_app

# 2. Optional: OpenGL 3.3 + Dear ImGui desktop viewer
cmake -B build_gui -DHOVERSLAM_BUILD_GUI=ON
cmake --build build_gui -j

# 3. Optional: pybind11 RL environment + PyTorch PPO trainer
cmake -B build_py -DHOVERSLAM_BUILD_PYTHON=ON
cmake --build build_py --target hoverslam_rl
python python/train_ppo.py

# 4. Optional: Compile C++20 core to WebAssembly (Emscripten)
emcmake cmake -B build_wasm
cmake --build build_wasm
```

---

## Repository Layout

```text
include/hoverslam/
  math.hpp            Fixed-size Vec3, Mat<R,C>, Hamilton Quat, xorshift64* RNG
  rocket_params.hpp   Falcon-9-class mass, inertia, propulsion & aero parameters
  sensors.hpp         Noisy 500 Hz IMU, 10 Hz GPS (w/ blackout), 50 Hz radar alt
  physics.hpp         Deterministic 6-DOF RK4, Tsiolkovsky burn, 4 grid fins, TVC
  ekf.hpp             15-state Error-State EKF (Joseph-form covariance update)
  mpc.hpp             Suicide-burn trigger + ZEM/ZEV receding-horizon guidance
  sim.hpp             Unified closed-loop deterministic Simulator
benchmarks/
  bench_physics.cpp   Nanosecond latency, 0-alloc proof, 1,000-flight CEP50/CEP95
src/
  bench.cpp           Fast 25-flight dispersion verifier
  main.cpp            OpenGL 3.3 + Dear ImGui desktop viewer (CLI fallback)
python/
  bindings.cpp        pybind11 Gymnasium-style RL wrapper
  train_ppo.py        PyTorch PPO training scaffold
docs/
  index.html          Full-bleed Kavan-style 3D Three.js + GLSL live simulation
  scene.js            Custom GLSL Mach plume, force arrows, 3σ EKF ellipsoid, cam director
  engine.js           1:1 500 Hz mathematical mirror of C++20 core headers
```

## License

MIT
