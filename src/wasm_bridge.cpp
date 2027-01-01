// ============================================================================
// Emscripten C++20 -> WebAssembly Bridge for Hoverslam AI
// Exposes the exact zero-allocation Simulator (6-DOF RK4 + 15-State ES-EKF
// + ZEM/ZEV MPC) directly to Three.js via a flat Float64 state buffer.
// ============================================================================

#include "hoverslam/sim.hpp"

#include <algorithm>
#include <array>
#include <cstdint>

#if defined(__EMSCRIPTEN__)
#include <emscripten/emscripten.h>
#define HS_EXPORT extern "C" EMSCRIPTEN_KEEPALIVE
#else
#define HS_EXPORT extern "C"
#endif

namespace {
hoverslam::Simulator g_sim{};
std::array<double, 48> g_state{};
hoverslam::Simulator g_ghost{}; // Open-loop unguided ghost for [G] comparison
std::array<double, 4> g_ghost_pos{};

void pack_state() noexcept {
    const auto& s = g_sim.truth;
    const auto& e = g_sim.ekf;
    const auto& t = g_sim.ctrl.telem;
    const auto& p = g_sim.params;
    const double mass = p.dry_mass + s.fuel_mass;
    const bool blackout = g_sim.scenario.gps_dropout && s.pos.z >= 250.0 && s.pos.z <= 600.0;

    // 0..2 truth pos (ENU)
    g_state[0] = s.pos.x; g_state[1] = s.pos.y; g_state[2] = s.pos.z;
    // 3..5 truth vel
    g_state[3] = s.vel.x; g_state[4] = s.vel.y; g_state[5] = s.vel.z;
    // 6..9 truth quat (w,x,y,z)
    g_state[6] = s.quat.w; g_state[7] = s.quat.x; g_state[8] = s.quat.y; g_state[9] = s.quat.z;
    // 10..12 ekf pos
    g_state[10] = e.pos.x; g_state[11] = e.pos.y; g_state[12] = e.pos.z;
    // 13..15 ekf 1-sigma pos (x,y,z)
    g_state[13] = std::sqrt(std::max(0.0, e.P(0, 0)));
    g_state[14] = std::sqrt(std::max(0.0, e.P(1, 1)));
    g_state[15] = std::sqrt(std::max(0.0, e.P(2, 2)));
    // 16..20 propulsion & actuators
    g_state[16] = s.fuel_mass;
    g_state[17] = s.act.throttle;
    g_state[18] = s.act.gimbal_x;
    g_state[19] = s.act.gimbal_y;
    g_state[20] = s.leg_deploy;
    // 21..23 fins & aero
    g_state[21] = s.act.fin_x;
    g_state[22] = s.act.fin_y;
    g_state[23] = s.dynamic_pressure;
    // 24..27 mass, mdot, dv, time
    g_state[24] = mass;
    g_state[25] = s.mdot;
    g_state[26] = p.tsiolkovsky_dv(s.fuel_mass);
    g_state[27] = s.time;
    // 28..30 wind world
    g_state[28] = s.wind_world.x;
    g_state[29] = s.wind_world.y;
    g_state[30] = p.air_density(s.pos.z);
    // 31..33 commanded accel world
    g_state[31] = t.cmd_accel_world.x;
    g_state[32] = t.cmd_accel_world.y;
    g_state[33] = t.cmd_accel_world.z;
    // 34..37 guidance & EKF status
    g_state[34] = t.z_burn;
    g_state[35] = t.t_go;
    g_state[36] = static_cast<double>(g_sim.phase);
    g_state[37] = blackout ? 1.0 : 0.0;
    // 38..41 grounded, success, posErr, tiltDeg
    g_state[38] = s.grounded ? 1.0 : 0.0;
    g_state[39] = g_sim.result.success ? 1.0 : 0.0;
    g_state[40] = g_sim.result.touchdown_pos_err;
    g_state[41] = g_sim.result.touchdown_tilt_deg;
    // 42..44 EKF trace, fin force magnitude, touchdown vz
    g_state[42] = e.P(0, 0) + e.P(1, 1) + e.P(2, 2);
    g_state[43] = 4.0 * std::min(s.dynamic_pressure, 95000.0) * p.fin_area * p.fin_cl_alpha *
                  std::hypot(s.act.fin_x, s.act.fin_y);
    g_state[44] = g_sim.result.touchdown_vz;
    // 45..47 ghost open-loop pos
    g_state[45] = g_ghost.truth.pos.x;
    g_state[46] = g_ghost.truth.pos.y;
    g_state[47] = g_ghost.truth.pos.z;
}
} // namespace

HS_EXPORT void hs_reset(
    std::uint32_t seed,
    double px, double py, double pz,
    double vx, double vy, double vz,
    double roll_deg, double pitch_deg, double yaw_deg,
    double wind_x, double wind_y) {
    hoverslam::ScenarioConfig cfg{};
    cfg.seed = static_cast<std::uint64_t>(seed);
    cfg.init_pos = {px, py, pz};
    cfg.init_vel = {vx, vy, vz};
    cfg.init_euler_deg = {roll_deg, pitch_deg, yaw_deg};
    cfg.init_omega = {0.02, -0.02, 0.01};
    cfg.init_fuel_mass = 9800.0;
    cfg.wind = {wind_x, wind_y, true, 4.2};
    cfg.sensor_noise_scale = 1.1;
    cfg.gps_dropout = true;
    g_sim.reset(cfg, hoverslam::GuidanceMode::MPC_HOVERSLAM);
    g_ghost.reset(cfg, hoverslam::GuidanceMode::OPEN_LOOP);
    pack_state();
}

HS_EXPORT void hs_step_n(int n) {
    for (int i = 0; i < n; ++i) {
        if (!g_sim.truth.grounded) g_sim.step();
        if (!g_ghost.truth.grounded) g_ghost.step();
    }
    pack_state();
}

HS_EXPORT const double* hs_state_ptr() {
    return g_state.data();
}

HS_EXPORT int hs_state_len() {
    return static_cast<int>(g_state.size());
}

HS_EXPORT double hs_sizeof_sim() {
    return static_cast<double>(sizeof(hoverslam::Simulator));
}
