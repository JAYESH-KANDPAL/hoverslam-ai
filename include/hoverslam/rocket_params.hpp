#pragma once

#include "hoverslam/math.hpp"

namespace hoverslam {

// ============================================================================
// First-stage reusable booster parameters (inspired by Falcon 9 class)
// Scaled for responsive real-time terminal landing simulation.
// ============================================================================
struct RocketParams {
    // Mass properties
    double dry_mass = 25600.0;          // kg (empty booster + legs + grid fins)
    double init_fuel_mass = 12000.0;    // kg (landing propellant reserve)
    double isp = 282.0;                 // s (sea-level Merlin 1D class)

    // Geometry
    double height = 41.2;               // m (booster length)
    double diameter = 3.66;             // m (airframe diameter)
    double nozzle_offset = 14.0;        // m (CoM to gimbal pivot, nominal)
    double grid_fin_offset = 24.0;      // m (CoM to grid fin hinge plane)
    double leg_span = 18.0;             // m (deployed landing leg diameter)

    // Propulsion (single center engine hoverslam mode)
    double max_thrust = 845000.0;       // N (100% throttle, ~845 kN)
    double min_throttle = 0.40;         // minimum deep throttle (40% -> suicide burn!)
    double throttle_tau = 0.06;         // s (first-order engine lag)
    double max_gimbal_rad = 10.0 * kDeg2Rad;
    double gimbal_tau = 0.04;           // s (TVC actuator lag)

    // Aerodynamics & 4 steerable grid fins
    double cross_section_area = 10.52;  // m^2 (pi * r^2)
    double side_area = 150.8;           // m^2 (projected body side area)
    double cd_axial = 0.82;             // bluff-base axial drag coefficient
    double cd_normal = 1.15;            // crossflow drag coefficient
    double fin_area = 1.85;             // m^2 per grid fin (4 fins total)
    double fin_cl_alpha = 2.65;         // lift-curve slope (per rad)
    double max_fin_rad = 20.0 * kDeg2Rad;
    double fin_tau = 0.05;              // s (hydraulic actuator lag)

    // Atmospheric model (exponential scale height)
    double rho0 = 1.225;                // kg/m^3 at sea level
    double scale_height = 8500.0;       // m

    // Landing success envelope
    double pad_radius = 12.0;           // m
    double max_touchdown_vz = 4.2;      // m/s
    double max_touchdown_vh = 3.0;      // m/s
    double max_touchdown_tilt = 7.5 * kDeg2Rad;

    // Physics / controller rate
    double dt = 0.002;                  // 500 Hz deterministic fixed step

    [[nodiscard]] double air_density(double altitude_m) const noexcept {
        return rho0 * std::exp(-clamp(altitude_m, 0.0, 120000.0) / scale_height);
    }

    // Diagonal inertia tensor in body frame accounting for fuel burn
    // (uniform cylinder approximation + propellant distribution)
    [[nodiscard]] Vec3 inertia_diag(double mass) const noexcept {
        const double r = 0.5 * diameter;
        const double h = height;
        const double i_transverse = (1.0 / 12.0) * mass * (3.0 * r * r + h * h);
        const double i_roll = 0.5 * mass * r * r;
        return {i_transverse, i_transverse, i_roll};
    }

    // Remaining Tsiolkovsky delta-v capacity
    [[nodiscard]] double tsiolkovsky_dv(double fuel_mass) const noexcept {
        if (fuel_mass <= 0.0) return 0.0;
        return isp * kG0 * std::log((dry_mass + fuel_mass) / dry_mass);
    }

    [[nodiscard]] double max_min_thrust() const noexcept { return max_thrust * min_throttle; }
};

struct WindConfig {
    double base_x = 8.0;     // m/s steady East crosswind
    double base_y = -3.0;    // m/s steady North crosswind
    bool gusts_enabled = true;
    double gust_amp = 6.5;   // m/s peak gust oscillation
};

struct ScenarioConfig {
    Vec3 init_pos{180.0, -90.0, 1650.0};    // m (East, North, Alt AGL)
    Vec3 init_vel{-26.0, 12.0, -142.0};     // m/s
    Vec3 init_euler_deg{-6.0, 10.0, 18.0};  // deg (roll, pitch, yaw)
    Vec3 init_omega{0.02, -0.03, 0.01};     // rad/s
    double init_fuel_mass = 9800.0;         // kg
    WindConfig wind{};
    double sensor_noise_scale = 1.0;
    bool gps_dropout = false;
    std::uint64_t seed = 20270101ULL;
};

enum class GuidanceMode : std::uint8_t {
    MPC_HOVERSLAM = 0,
    PD_BASELINE = 1,
    OPEN_LOOP = 2
};

enum class FlightPhase : std::uint8_t {
    AERO_GLIDE = 0,
    IGNITION_WAIT = 1,
    HOVERSLAM = 2,
    FINAL_TOUCHDOWN = 3,
    LANDED = 4,
    CRASHED = 5
};

inline const char* phase_name(FlightPhase p) noexcept {
    switch (p) {
        case FlightPhase::AERO_GLIDE:      return "AERO_GLIDE";
        case FlightPhase::IGNITION_WAIT:   return "IGNITION_WAIT";
        case FlightPhase::HOVERSLAM:       return "HOVERSLAM";
        case FlightPhase::FINAL_TOUCHDOWN: return "FINAL_TOUCHDOWN";
        case FlightPhase::LANDED:          return "LANDED";
        case FlightPhase::CRASHED:         return "CRASHED";
    }
    return "UNKNOWN";
}

} // namespace hoverslam
