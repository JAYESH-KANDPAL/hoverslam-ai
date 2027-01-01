<div align="center">

# HOVERSLAM AI

**Hard Real-Time 6-DOF Propulsive Rocket Landing Engine · 15-State Joseph-Form ES-EKF · ZEM/ZEV Optimal Guidance**  
*Zero heap allocations on the 500 Hz hot path. Compiled directly from C++20 to WebAssembly.*

[![C++20 CI & CTest](https://github.com/JAYESH-KANDPAL/hoverslam-ai/actions/workflows/ci.yml/badge.svg)](https://github.com/JAYESH-KANDPAL/hoverslam-ai/actions/workflows/ci.yml)
[![Live WASM 3D Sim](https://img.shields.io/badge/LIVE_C++20_WASM_SIM-LAUNCH-38bdf8?style=flat-square&logo=webassembly)](https://jayesh-kandpal.github.io/hoverslam-ai/)
[![Zero Heap](https://img.shields.io/badge/HOT_PATH_ALLOCS-0_BYTES-22c55e?style=flat-square)](benchmarks/bench_gnc.cpp)

[**Launch Live C++20 WebAssembly Walkthrough →**](https://jayesh-kandpal.github.io/hoverslam-ai/)

</div>

---

## Industrial Problems Solved

| Domain | Production Problem | How `hoverslam-ai` Solves It |
| :--- | :--- | :--- |
| **Aerospace / Defense** *(SpaceX, Anduril)* | Terminal guidance under GNSS jamming / GPS denial | **15-State Joseph-Form ES-EKF** fuses noisy 500 Hz IMU + 50 Hz radar altimeter during a `600 m → 250 m` GPS blackout, visibly bounding $3\sigma$ drift and re-converging on GPS re-lock. |
| **Autonomous Vehicles / Robotics** *(Tesla, Waymo)* | Real-time fault-tolerant trajectory re-planning under disturbances | Closed-form **ZEM/ZEV Optimal Guidance** re-solves at 500 Hz against altitude-dependent crosswind shear, variable mass depletion, and actuator throttle/gimbal limits. |
| **Low-Latency Systems / HFT** *(Jane Street, Citadel, NVIDIA)* | Deterministic tail latency with zero GC / allocator jitter | Strictly stack-allocated **C++20** hot loop (`Mat<15,15>`, fixed-size RK4, no `std::vector` resizing) verified programmatically with a global `operator new` trap (**0 bytes allocated**). |

---

## System Architecture

```mermaid
flowchart LR
    A["6-DOF RK4 Plant<br/>(Quaternions · Tsiolkovsky · 4 Grid Fins)"] --> B["Noisy Sensor Suite<br/>(500 Hz IMU · 10 Hz GPS · 50 Hz Radar)"]
    B --> C["15-State ES-EKF<br/>(Joseph-Form Covariance Update)"]
    C --> D["ZEM/ZEV Optimal Guidance<br/>(Suicide-Burn Trigger + Authority Split)"]
    D -->|"Throttle · TVC Gimbal · Grid Fins"| A
    C -.->|"Emscripten WASM"| E["Three.js + Custom GLSL<br/>(Ballistic Arc · ZEM Line · 3σ Ellipsoid)"]
```

---

## First-Principles Mathematical Formulation

### 1. Quaternion Rigid-Body Kinematics (`include/hoverslam/physics.hpp`)
$$\dot{\mathbf{q}} = \frac{1}{2}\,\mathbf{q} \otimes \begin{bmatrix} 0 \\ \boldsymbol{\omega} \end{bmatrix}, \qquad I(m)\dot{\boldsymbol{\omega}} = \boldsymbol{\tau}_{\text{TVC}} + \boldsymbol{\tau}_{\text{fins}} + \boldsymbol{\tau}_{\text{damp}} - \boldsymbol{\omega} \times (I(m)\boldsymbol{\omega})$$

### 2. Tsiolkovsky Variable-Mass Propellant Burn (`include/hoverslam/physics.hpp`)
$$\dot{m} = -\frac{\|T\|}{I_{sp}\,g_0}, \qquad \Delta v_{\text{rem}} = I_{sp}\,g_0 \ln\!\left(\frac{m_{\text{dry}} + m_{\text{fuel}}}{m_{\text{dry}}}\right)$$

### 3. 15-State Joseph-Form ES-EKF (`include/hoverslam/ekf.hpp`)
Error state $\delta\mathbf{x} = [\delta\mathbf{p},\,\delta\mathbf{v},\,\delta\boldsymbol{\theta},\,\delta\mathbf{b}_a,\,\delta\mathbf{b}_g]^T \in \mathbb{R}^{15}$:

$$\mathbf{K} = \mathbf{P}\mathbf{H}^T(\mathbf{H}\mathbf{P}\mathbf{H}^T + \mathbf{R})^{-1}, \qquad \mathbf{P} \leftarrow (\mathbf{I} - \mathbf{K}\mathbf{H})\mathbf{P}(\mathbf{I} - \mathbf{K}\mathbf{H})^T + \mathbf{K}\mathbf{R}\mathbf{K}^T$$

### 4. ZEM / ZEV Optimal Terminal Guidance (`include/hoverslam/mpc.hpp`)
$$\mathbf{a}_{\text{cmd}} = \frac{6\,\mathbf{ZEM}}{t_{go}^2} - \frac{2\,\mathbf{ZEV}}{t_{go}}, \qquad z_{\text{burn}} = \frac{v_z^2}{2 a_{\text{net}}} + z_{\text{margin}}$$

---

## Interactive Walkthrough Controls (Live WASM Sim)

The live site runs a **single deterministic flight** (`Spawn → Solve → Hold Safely on Touchdown`) directly on compiled `hoverslam.wasm`:

- **Timeline Scrubber (bottom edge):** Scrub backward/forward through the pre-allocated 500 Hz ring buffer to inspect every force arrow, ballistic arc, ZEM error line, and live equation at any millisecond.
- **Dynamic Phase-Highlighted Equations:** Automatically spotlights `Aero Glide`, `GPS Blackout`, and `Hoverslam Burn` with a 1-line engineering takeaway.
- **Phase-Space Plot (`h` vs. `Vz`):** Watch the booster free-fall and intercept the theoretical dashed suicide-burn ignition curve.
- **Keyboard Shortcuts:** `[N]` new randomized seed · `[Space]` pause/resume · `[G]` toggle open-loop uncontrolled ghost · `[H]` toggle HUD · `[0/1/2/3]` camera modes.

---

## Build, Invariant Tests & Reproducible Benchmarks

```bash
# 1. Native C++20 Build + CTest Mathematical Invariant Suite
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure

# 2. 1,000,000-step Zero-Allocation Nanosecond Benchmark (mean / p99 / p99.9)
./build/bench_gnc

# 3. 1,000-flight Monte Carlo CEP50/CEP95 Dispersion Benchmark
./build/bench_physics

# 4. Compile C++20 Core Directly to WebAssembly (Emscripten)
emcmake cmake -B build_wasm -DCMAKE_BUILD_TYPE=Release
cmake --build build_wasm --target hoverslam_wasm -j

# 5. Optional: Desktop OpenGL 3.3 + Dear ImGui / pybind11 PPO Trainer
cmake -B build_gui -DHOVERSLAM_BUILD_GUI=ON && cmake --build build_gui -j
cmake -B build_py -DHOVERSLAM_BUILD_PYTHON=ON && cmake --build build_py --target hoverslam_rl
```

### Automated Mathematical Invariants (`tests/test_invariants.cpp`)
1. **Unit Quaternion Norm Preservation:** $|\|\mathbf{q}\| - 1.0| < 10^{-12}$ after 100,000 RK4 steps.
2. **ES-EKF Covariance Symmetry & Positive-Definiteness:** Preserved under Joseph-form updates across a 15-second GPS blackout.
3. **Torque-Free Conservation Laws:** Linear/angular momentum and rotational kinetic energy conserved when thrust/drag/gravity are zeroed.
4. **500-Flight Monte Carlo Safety Envelope:** Randomized entry states with wind shear and `600 m → 250 m` GPS blackout.

---

## License

MIT
