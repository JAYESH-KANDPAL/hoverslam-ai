#pragma once

#include "hoverslam/math.hpp"
#include "hoverslam/rocket_params.hpp"

namespace hoverslam {

struct ControlCmd {
    bool engine_on = false;
    double throttle = 0.0;      // [0, 1] (clamped to [min_throttle, 1] when engine_on)
    double gimbal_x = 0.0;      // rad (pitch around body X -> lateral Y thrust)
    double gimbal_y = 0.0;      // rad (pitch around body Y -> lateral X thrust)
    double fin_x = 0.0;         // rad (aero pitch/roll command around body X)
    double fin_y = 0.0;         // rad (aero pitch/roll command around body Y)
    double fin_roll = 0.0;      // rad (differential roll deflection)
};

struct ActuatorState {
    double thrust = 0.0;        // N
    double throttle = 0.0;      // [0, 1]
    double gimbal_x = 0.0;      // rad
    double gimbal_y = 0.0;      // rad
    double fin_x = 0.0;         // rad
    double fin_y = 0.0;         // rad
    double fin_roll = 0.0;      // rad
};

struct RocketState {
    Vec3 pos{};                 // world ENU position (m)
    Vec3 vel{};                 // world ENU velocity (m/s)
    Quat quat = Quat::identity(); // body -> world
    Vec3 omega{};               // body angular velocity (rad/s)
    double fuel_mass = 0.0;     // kg
    ActuatorState act{};
    double time = 0.0;          // s

    // Derived diagnostics updated every step (zero heap alloc)
    Vec3 true_specific_force_body{};
    double dynamic_pressure = 0.0;  // Pa
    double mdot = 0.0;              // kg/s (fuel burn rate)
    double twr = 0.0;               // instantaneous thrust-to-weight
    double leg_deploy = 0.0;        // [0, 1]
    Vec3 wind_world{};              // m/s
    bool grounded = false;
};

struct ForceTorque {
    Vec3 force_world{};
    Vec3 torque_body{};
    Vec3 specific_force_body{};
    double q_dyn = 0.0;
};

// ============================================================================
// Deterministic 6-DOF Rigid-Body Physics Engine
// - Unit quaternion kinematics (RK4)
// - Variable-mass Tsiolkovsky propellant burn: mdot = -T / (Isp * g0)
// - Dynamic inertia tensor update I(m)
// - 4 steerable aerodynamic grid fins + bluff-body drag
// - Gimbaled TVC thrust vectoring
// - Wind shear + harmonic gusts
// Zero heap allocations on the hot path.
// ============================================================================
class PhysicsEngine {
public:
    static Vec3 compute_wind(const WindConfig& cfg, double alt, double t) noexcept {
        // Wind shear decreases smoothly near the surface
        const double shear = 0.45 + 0.55 * clamp(alt / 600.0, 0.0, 1.0);
        double gx = 0.0;
        double gy = 0.0;
        if (cfg.gusts_enabled) {
            gx = cfg.gust_amp * (0.62 * std::sin(0.55 * t + 0.7) + 0.38 * std::sin(1.37 * t + 2.1));
            gy = cfg.gust_amp * (0.55 * std::cos(0.47 * t + 1.3) + 0.45 * std::sin(1.13 * t + 0.4));
        }
        return {(cfg.base_x + gx) * shear, (cfg.base_y + gy) * shear, 0.0};
    }

    static ForceTorque eval_forces(
        const RocketParams& p,
        const WindConfig& wind_cfg,
        const Vec3& pos,
        const Vec3& vel,
        const Quat& quat,
        const Vec3& omega,
        double fuel_mass,
        const ActuatorState& act,
        double t) noexcept {
        ForceTorque out{};
        const double mass = p.dry_mass + std::max(0.0, fuel_mass);
        const Vec3 wind = compute_wind(wind_cfg, pos.z, t);
        const Vec3 v_air_w = vel - wind;
        const Vec3 v_air_b = quat.inv_rotate(v_air_w);
        const double speed_sq = v_air_w.norm_sq();
        const double speed = std::sqrt(speed_sq);
        const double rho = p.air_density(pos.z);
        const double q_dyn = 0.5 * rho * speed_sq;
        out.q_dyn = q_dyn;

        // 1. Engine thrust force & TVC torque (body frame)
        Vec3 thrust_b{};
        Vec3 tau_tvc{};
        if (act.thrust > 0.0 && fuel_mass > 0.0) {
            const double gx = act.gimbal_x;
            const double gy = act.gimbal_y;
            const Vec3 thrust_dir{
                std::sin(gy) * std::cos(gx),
                -std::sin(gx),
                std::cos(gx) * std::cos(gy)
            };
            thrust_b = thrust_dir * act.thrust;
            const Vec3 r_nozzle{0.0, 0.0, -p.nozzle_offset};
            tau_tvc = r_nozzle.cross(thrust_b);
        }

        // 2. Bluff-body aerodynamic drag (axial + crossflow)
        Vec3 aero_b{};
        Vec3 tau_aero{};
        if (speed > 0.1) {
            const double vx = v_air_b.x;
            const double vy = v_air_b.y;
            const double vz = v_air_b.z;
            const double drag_x = -0.5 * rho * p.side_area * p.cd_normal * std::fabs(vx) * vx;
            const double drag_y = -0.5 * rho * p.side_area * p.cd_normal * std::fabs(vy) * vy;
            const double drag_z = -0.5 * rho * p.cross_section_area * p.cd_axial * std::fabs(vz) * vz;
            aero_b = {drag_x, drag_y, drag_z};

            // Slight center-of-pressure offset stabilizes/destabilizes passively
            const Vec3 r_cp{0.0, 0.0, 3.2};
            tau_aero += r_cp.cross(aero_b);

            // 3. Four articulated aerodynamic grid fins (top of booster)
            // Control authority scales directly with dynamic pressure q_dyn.
            const double q_eff = std::min(q_dyn, 95000.0);
            const double fin_force_gain = 4.0 * q_eff * p.fin_area * p.fin_cl_alpha;
            // Incoming axial wind sign: while descending backward (-Z_b), v_air_b.z < 0
            const double flow_dir = (vz <= 0.0) ? 1.0 : -1.0;
            const double fx_fin = flow_dir * fin_force_gain * clamp(act.fin_y, -p.max_fin_rad, p.max_fin_rad);
            const double fy_fin = -flow_dir * fin_force_gain * clamp(act.fin_x, -p.max_fin_rad, p.max_fin_rad);
            const Vec3 fin_force_b{fx_fin, fy_fin, 0.0};
            const Vec3 r_fin{0.0, 0.0, p.grid_fin_offset};
            aero_b += fin_force_b;
            tau_aero += r_fin.cross(fin_force_b);

            // Differential roll from grid fins
            tau_aero.z += 2.2 * q_eff * p.fin_area * p.diameter * clamp(act.fin_roll, -p.max_fin_rad, p.max_fin_rad);
        }

        // Aerodynamic angular damping
        const double damp = 12000.0 + 18.0 * q_dyn;
        const Vec3 tau_damp{-damp * omega.x, -damp * omega.y, -0.35 * damp * omega.z};

        const Vec3 total_non_grav_b = thrust_b + aero_b;
        const Vec3 total_non_grav_w = quat.rotate(total_non_grav_b);
        const Vec3 grav_w{0.0, 0.0, -mass * kG0};

        out.force_world = total_non_grav_w + grav_w;
        out.torque_body = tau_tvc + tau_aero + tau_damp;
        // IMU measures specific force f = (F_non_grav) / m in body frame
        out.specific_force_body = total_non_grav_b / mass;
        return out;
    }

    static void step(
        const RocketParams& p,
        const WindConfig& wind_cfg,
        RocketState& s,
        const ControlCmd& cmd,
        double dt) noexcept {
        if (s.grounded) return;

        // First-order actuator lags (engine throttle, TVC gimbal, grid fins)
        const double target_throttle = (cmd.engine_on && s.fuel_mass > 0.0)
            ? clamp(cmd.throttle, p.min_throttle, 1.0)
            : 0.0;
        const double a_th = 1.0 - std::exp(-dt / p.throttle_tau);
        const double a_gm = 1.0 - std::exp(-dt / p.gimbal_tau);
        const double a_fn = 1.0 - std::exp(-dt / p.fin_tau);

        s.act.throttle += a_th * (target_throttle - s.act.throttle);
        if (!cmd.engine_on && s.act.throttle < 0.015) s.act.throttle = 0.0;
        s.act.thrust = (s.fuel_mass > 0.0) ? (s.act.throttle * p.max_thrust) : 0.0;

        s.act.gimbal_x += a_gm * (clamp(cmd.gimbal_x, -p.max_gimbal_rad, p.max_gimbal_rad) - s.act.gimbal_x);
        s.act.gimbal_y += a_gm * (clamp(cmd.gimbal_y, -p.max_gimbal_rad, p.max_gimbal_rad) - s.act.gimbal_y);
        s.act.fin_x += a_fn * (clamp(cmd.fin_x, -p.max_fin_rad, p.max_fin_rad) - s.act.fin_x);
        s.act.fin_y += a_fn * (clamp(cmd.fin_y, -p.max_fin_rad, p.max_fin_rad) - s.act.fin_y);
        s.act.fin_roll += a_fn * (clamp(cmd.fin_roll, -p.max_fin_rad, p.max_fin_rad) - s.act.fin_roll);

        // RK4 integration of 6-DOF state (pos, vel, quat, omega, fuel_mass)
        struct Deriv {
            Vec3 dp, dv;
            Quat dq;
            Vec3 dw;
            double dm;
        };

        auto eval_deriv = [&](const Vec3& pos, const Vec3& vel, const Quat& q,
                              const Vec3& w, double fuel, double t) noexcept -> Deriv {
            const double m = p.dry_mass + std::max(0.0, fuel);
            const Vec3 I = p.inertia_diag(m);
            const ForceTorque ft = eval_forces(p, wind_cfg, pos, vel, q, w, fuel, s.act, t);
            const Vec3 Iw{I.x * w.x, I.y * w.y, I.z * w.z};
            const Vec3 wxIw = w.cross(Iw);
            const Vec3 dw{
                (ft.torque_body.x - wxIw.x) / I.x,
                (ft.torque_body.y - wxIw.y) / I.y,
                (ft.torque_body.z - wxIw.z) / I.z
            };
            const double mdot = (fuel > 0.0) ? (-s.act.thrust / (p.isp * kG0)) : 0.0;
            return {vel, ft.force_world / m, q.derivative(w), dw, mdot};
        };

        auto add_q = [](const Quat& q, const Quat& dq, double h) noexcept -> Quat {
            return Quat{q.w + dq.w * h, q.x + dq.x * h, q.y + dq.y * h, q.z + dq.z * h}.normalized();
        };

        const double t0 = s.time;
        const Deriv k1 = eval_deriv(s.pos, s.vel, s.quat, s.omega, s.fuel_mass, t0);
        const Deriv k2 = eval_deriv(
            s.pos + k1.dp * (0.5 * dt), s.vel + k1.dv * (0.5 * dt),
            add_q(s.quat, k1.dq, 0.5 * dt), s.omega + k1.dw * (0.5 * dt),
            std::max(0.0, s.fuel_mass + k1.dm * (0.5 * dt)), t0 + 0.5 * dt);
        const Deriv k3 = eval_deriv(
            s.pos + k2.dp * (0.5 * dt), s.vel + k2.dv * (0.5 * dt),
            add_q(s.quat, k2.dq, 0.5 * dt), s.omega + k2.dw * (0.5 * dt),
            std::max(0.0, s.fuel_mass + k2.dm * (0.5 * dt)), t0 + 0.5 * dt);
        const Deriv k4 = eval_deriv(
            s.pos + k3.dp * dt, s.vel + k3.dv * dt,
            add_q(s.quat, k3.dq, dt), s.omega + k3.dw * dt,
            std::max(0.0, s.fuel_mass + k3.dm * dt), t0 + dt);

        const double h6 = dt / 6.0;
        s.pos += (k1.dp + 2.0 * k2.dp + 2.0 * k3.dp + k4.dp) * h6;
        s.vel += (k1.dv + 2.0 * k2.dv + 2.0 * k3.dv + k4.dv) * h6;
        s.quat = Quat{
            s.quat.w + (k1.dq.w + 2.0 * k2.dq.w + 2.0 * k3.dq.w + k4.dq.w) * h6,
            s.quat.x + (k1.dq.x + 2.0 * k2.dq.x + 2.0 * k3.dq.x + k4.dq.x) * h6,
            s.quat.y + (k1.dq.y + 2.0 * k2.dq.y + 2.0 * k3.dq.y + k4.dq.y) * h6,
            s.quat.z + (k1.dq.z + 2.0 * k2.dq.z + 2.0 * k3.dq.z + k4.dq.z) * h6
        }.normalized();
        s.omega += (k1.dw + 2.0 * k2.dw + 2.0 * k3.dw + k4.dw) * h6;
        s.fuel_mass = std::max(0.0, s.fuel_mass + (k1.dm + 2.0 * k2.dm + 2.0 * k3.dm + k4.dm) * h6);
        s.time += dt;

        // Refresh diagnostics
        const ForceTorque ft = eval_forces(
            p, wind_cfg, s.pos, s.vel, s.quat, s.omega, s.fuel_mass, s.act, s.time);
        const double total_mass = p.dry_mass + s.fuel_mass;
        s.true_specific_force_body = ft.specific_force_body;
        s.dynamic_pressure = ft.q_dyn;
        s.mdot = (s.fuel_mass > 0.0) ? (s.act.thrust / (p.isp * kG0)) : 0.0;
        s.twr = s.act.thrust / (total_mass * kG0);
        s.wind_world = compute_wind(wind_cfg, s.pos.z, s.time);

        // Landing leg deployment below 110 m AGL
        if (s.pos.z < 110.0) {
            s.leg_deploy = clamp(s.leg_deploy + dt * 0.55, 0.0, 1.0);
        }

        // Ground contact
        if (s.pos.z <= 0.0) {
            s.pos.z = 0.0;
            s.grounded = true;
        }
    }
};

} // namespace hoverslam
