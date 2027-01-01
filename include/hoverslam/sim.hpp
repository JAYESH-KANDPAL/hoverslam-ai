#pragma once

#include "hoverslam/ekf.hpp"
#include "hoverslam/math.hpp"
#include "hoverslam/mpc.hpp"
#include "hoverslam/physics.hpp"
#include "hoverslam/rocket_params.hpp"
#include "hoverslam/sensors.hpp"

namespace hoverslam {

struct LandingResult {
    bool landed = false;
    bool success = false;
    double touchdown_pos_err = 0.0;     // m from pad center
    double touchdown_vz = 0.0;          // m/s vertical impact speed
    double touchdown_vh = 0.0;          // m/s horizontal speed
    double touchdown_tilt_deg = 0.0;    // deg from vertical
    double fuel_remaining = 0.0;        // kg
    double ekf_pos_err = 0.0;           // m
    double duration_s = 0.0;            // s
};

// ============================================================================
// Unified Deterministic Closed-Loop Simulator
// Connects 6-DOF Physics <-> Noisy Sensors <-> 15-State ES-EKF <-> MPC
// Zero heap allocations in step().
// ============================================================================
class Simulator {
public:
    RocketParams params{};
    ScenarioConfig scenario{};
    GuidanceMode mode = GuidanceMode::MPC_HOVERSLAM;

    RocketState truth{};
    ErrorStateEKF ekf{};
    SensorSuite sensors{};
    HoverslamController ctrl{};
    ControlCmd last_cmd{};
    FlightPhase phase = FlightPhase::AERO_GLIDE;
    LandingResult result{};

    void reset(const ScenarioConfig& cfg, GuidanceMode m = GuidanceMode::MPC_HOVERSLAM) noexcept {
        scenario = cfg;
        mode = m;
        rng_ = Rng(cfg.seed);

        truth = RocketState{};
        truth.pos = cfg.init_pos;
        truth.vel = cfg.init_vel;
        const Vec3 eul = cfg.init_euler_deg * kDeg2Rad;
        // Build quaternion from ZYX euler angles
        const Quat qz = Quat::from_rotvec({0.0, 0.0, eul.z});
        const Quat qy = Quat::from_rotvec({0.0, eul.y, 0.0});
        const Quat qx = Quat::from_rotvec({eul.x, 0.0, 0.0});
        truth.quat = (qz * qy * qx).normalized();
        truth.omega = cfg.init_omega;
        truth.fuel_mass = clamp(cfg.init_fuel_mass, 0.0, params.init_fuel_mass);
        truth.wind_world = PhysicsEngine::compute_wind(cfg.wind, truth.pos.z, 0.0);

        sensors.reset(rng_, cfg.sensor_noise_scale);
        // Slightly perturbed initial EKF estimate to demonstrate live convergence
        ekf.reset(
            truth.pos + Vec3{1.5, -1.2, 2.0},
            truth.vel + Vec3{-0.4, 0.3, -0.5},
            truth.quat);
        ctrl.reset();
        last_cmd = {};
        phase = FlightPhase::AERO_GLIDE;
        result = {};
    }

    // Advance simulation by one fixed physics step (default 500 Hz, dt = 2 ms).
    // Strictly zero heap allocations.
    void step() noexcept {
        if (truth.grounded) return;

        // 1. Guidance & MPC Controller runs on EKF-estimated state (closed-loop!)
        last_cmd = ctrl.compute(
            params,
            ekf.pos,
            ekf.vel,
            ekf.quat,
            truth.omega, // body gyro rate closely tracked by bias-corrected IMU
            truth.fuel_mass,
            truth.dynamic_pressure,
            mode);

        // 2. Step truth 6-DOF physics (RK4 + Tsiolkovsky + grid fins + TVC)
        PhysicsEngine::step(params, scenario.wind, truth, last_cmd, params.dt);

        // 3. Sample noisy sensors
        const ImuMeasurement imu = sensors.sample_imu(
            truth.true_specific_force_body, truth.omega, params.dt, rng_);
        const GpsMeasurement gps = sensors.sample_gps(
            truth.pos, truth.vel, scenario.gps_dropout, truth.pos.z, rng_);
        const AltMeasurement alt = sensors.sample_altimeter(truth.pos.z, rng_);

        // 4. Fuse sensors in 15-State Error-State EKF
        ekf.predict(imu, params.dt);
        ekf.update_gps(gps);
        ekf.update_altimeter(alt);

        phase = ctrl.telem.phase;

        // 5. Evaluate touchdown criteria when grounded
        if (truth.grounded) {
            const double r_xy = std::sqrt(truth.pos.x * truth.pos.x + truth.pos.y * truth.pos.y);
            const double vh = std::sqrt(truth.vel.x * truth.vel.x + truth.vel.y * truth.vel.y);
            const double vz_abs = std::fabs(truth.vel.z);
            const double tilt_rad = truth.quat.tilt_angle();

            const bool ok = (r_xy <= params.pad_radius * 1.5) &&
                            (vz_abs <= params.max_touchdown_vz) &&
                            (vh <= params.max_touchdown_vh) &&
                            (tilt_rad <= params.max_touchdown_tilt);

            phase = ok ? FlightPhase::LANDED : FlightPhase::CRASHED;
            result.landed = true;
            result.success = ok;
            result.touchdown_pos_err = r_xy;
            result.touchdown_vz = vz_abs;
            result.touchdown_vh = vh;
            result.touchdown_tilt_deg = tilt_rad * kRad2Deg;
            result.fuel_remaining = truth.fuel_mass;
            result.ekf_pos_err = (ekf.pos - truth.pos).norm();
            result.duration_s = truth.time;
        }
    }

private:
    Rng rng_{20270101ULL};
};

} // namespace hoverslam
