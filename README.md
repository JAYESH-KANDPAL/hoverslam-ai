# Hoverslam AI — Autonomous Propulsive Rocket Landing Engine

A from-scratch, deterministic **6-DOF propulsive rocket landing engine** built in **C++20** with **zero heap allocations on the physics hot path**, featuring:

- **Deterministic 6-DOF Physics (`include/hoverslam/physics.hpp`)**:
  - Unit quaternion kinematics (Hamilton convention, RK4 integration)
  - Variable-mass **Tsiolkovsky propellant burn**: $\dot{m} = -\frac{\|T\|}{I_{sp} g_0}$ with dynamic inertia tensor $I(m)$
  - Bluff-body drag + **4 articulated aerodynamic grid fins** scaled by dynamic pressure $q_{\text{dyn}} = \frac{1}{2}\rho v^2$
  - Gimbaled TVC thrust vectoring with first-order actuator lags
  - Wind shear + harmonic gusts
- **15-State Error-State Extended Kalman Filter (`include/hoverslam/ekf.hpp`)**:
  - Error state $\delta x = [\delta p, \delta v, \delta \theta, \delta b_a, \delta b_g]^T \in \mathbb{R}^{15}$
  - 500 Hz IMU strapdown prediction + asynchronous 10 Hz GPS (with optional blackout!) & 50 Hz radar altimeter updates
  - **Joseph-form covariance update** $P = (I - KH)P(I - KH)^T + KRK^T$ for numerical stability
  - 100% stack-allocated `Mat<15,15>`
- **Real-Time Guidance & MPC (`include/hoverslam/mpc.hpp`)**:
  - Analytical suicide-burn (hoverslam) ignition altitude trigger
  - ZEM/ZEV optimal terminal guidance with 10-step receding-horizon quadratic cost evaluation
  - Smooth control authority blending between **grid fins** (high $q_{\text{dyn}}$) and **TVC gimbal** (powered descent)
  - Side-by-side comparison modes: `MPC_HOVERSLAM`, `PD_BASELINE`, `OPEN_LOOP`
- **Desktop OpenGL 3.3 + ImGui** (`src/main.cpp`), **pybind11 + PyTorch PPO Trainer** (`python/`), and **Zero-Allocation Verifier** (`src/bench.cpp`).
- **Interactive Live Browser Simulator** (`docs/`): 1:1 mathematical mirror running at 500 Hz with an interactive 3D orbit canvas, **live substituted equations**, real-time sparklines, wind/GPS blackout controls, and a 25-flight Monte Carlo dispersion bullseye.

## Live Browser Demo

**[Launch Hoverslam AI in Browser →](https://jayesh-kandpal.github.io/hoverslam-ai/)**

## Quick Build (C++20)

```bash
# Headless benchmark + zero-heap-allocation proof + 25-run Monte Carlo
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/hoverslam_bench
./build/hoverslam_app

# Optional: OpenGL 3.3 + Dear ImGui desktop viewer
cmake -B build_gui -DHOVERSLAM_BUILD_GUI=ON
cmake --build build_gui -j

# Optional: pybind11 RL environment for PyTorch PPO training
cmake -B build_py -DHOVERSLAM_BUILD_PYTHON=ON
cmake --build build_py --target hoverslam_rl
python python/train_ppo.py

# Optional: Compile C++20 core directly to WebAssembly
emcmake cmake -B build_wasm
cmake --build build_wasm
```

## Architecture

```text
include/hoverslam/
  math.hpp            Fixed-size Vec3, Mat<R,C>, Quat, Gauss-Jordan, xorshift64* RNG
  rocket_params.hpp   Falcon-9-class booster mass, inertia, propulsion, aero params
  sensors.hpp         Noisy 500 Hz IMU + 10 Hz GPS + 50 Hz radar altimeter
  physics.hpp         Deterministic 6-DOF RK4 physics + Tsiolkovsky + 4 grid fins
  ekf.hpp             15-state Error-State EKF with Joseph-form covariance update
  mpc.hpp             Suicide-burn trigger + ZEM/ZEV receding-horizon MPC guidance
  sim.hpp             Closed-loop Simulator wiring physics <-> sensors <-> EKF <-> MPC
src/
  bench.cpp           Global operator new trap proving 0 heap allocs + Monte Carlo
  main.cpp            OpenGL 3.3 + Dear ImGui viewer (with headless CLI fallback)
python/
  bindings.cpp        pybind11 Gymnasium-style wrapper
  train_ppo.py        Minimal PyTorch PPO trainer scaffold
docs/
  index.html          GitHub Pages interactive 3D browser simulator + live math panel
```

## License

MIT
