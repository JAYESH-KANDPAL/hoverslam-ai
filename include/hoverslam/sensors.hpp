#pragma once

#include "hoverslam/math.hpp"
#include "hoverslam/rocket_params.hpp"

namespace hoverslam {

struct ImuMeasurement {
    Vec3 accel{};       // specific force in body frame (m/s^2)
    Vec3 gyro{};        // angular velocity in body frame (rad/s)
};

struct GpsMeasurement {
    Vec3 pos{};         // world ENU position (m)
    Vec3 vel{};         // world ENU velocity (m/s)
    bool valid = false;
};

struct AltMeasurement {
    double altitude = 0.0; // radar AGL (m)
    bool valid = false;
};

// ============================================================================
// Realistic noisy IMU (500 Hz) + GPS (10 Hz) + Radar Altimeter (50 Hz)
// with random-walk bias drift and deterministic Box-Muller Gaussian noise.
// ============================================================================
class SensorSuite {
public:
    Vec3 accel_bias{};
    Vec3 gyro_bias{};

    double accel_noise_std = 0.18;      // m/s^2
    double gyro_noise_std = 0.0045;     // rad/s
    double accel_rw_std = 0.003;        // m/s^2 / sqrt(s)
    double gyro_rw_std = 0.00025;       // rad/s / sqrt(s)
    double gps_pos_std = 1.65;          // m
    double gps_vel_std = 0.35;          // m/s
    double alt_std = 0.45;              // m

    void reset(Rng& rng, double noise_scale) noexcept {
        scale_ = clamp(noise_scale, 0.0, 5.0);
        accel_bias = {
            0.12 * scale_ * rng.normal(),
            0.12 * scale_ * rng.normal(),
            0.15 * scale_ * rng.normal()
        };
        gyro_bias = {
            0.006 * scale_ * rng.normal(),
            0.006 * scale_ * rng.normal(),
            0.006 * scale_ * rng.normal()
        };
        tick_ = 0;
    }

    ImuMeasurement sample_imu(
        const Vec3& true_specific_force_body,
        const Vec3& true_omega_body,
        double dt,
        Rng& rng) noexcept {
        const double s_dt = std::sqrt(dt);
        accel_bias.x += accel_rw_std * scale_ * s_dt * rng.normal();
        accel_bias.y += accel_rw_std * scale_ * s_dt * rng.normal();
        accel_bias.z += accel_rw_std * scale_ * s_dt * rng.normal();

        gyro_bias.x += gyro_rw_std * scale_ * s_dt * rng.normal();
        gyro_bias.y += gyro_rw_std * scale_ * s_dt * rng.normal();
        gyro_bias.z += gyro_rw_std * scale_ * s_dt * rng.normal();

        ImuMeasurement m{};
        m.accel = true_specific_force_body + accel_bias + Vec3{
            accel_noise_std * scale_ * rng.normal(),
            accel_noise_std * scale_ * rng.normal(),
            accel_noise_std * scale_ * rng.normal()
        };
        m.gyro = true_omega_body + gyro_bias + Vec3{
            gyro_noise_std * scale_ * rng.normal(),
            gyro_noise_std * scale_ * rng.normal(),
            gyro_noise_std * scale_ * rng.normal()
        };
        return m;
    }

    GpsMeasurement sample_gps(
        const Vec3& true_pos,
        const Vec3& true_vel,
        bool dropout_enabled,
        double altitude_m,
        Rng& rng) noexcept {
        GpsMeasurement m{};
        // 10 Hz update when physics runs at 500 Hz (every 50 ticks)
        const bool is_due = (tick_ % 50) == 0;
        const bool in_blackout = dropout_enabled && (altitude_m >= 250.0 && altitude_m <= 600.0);
        if (is_due && !in_blackout) {
            m.valid = true;
            m.pos = true_pos + Vec3{
                gps_pos_std * scale_ * rng.normal(),
                gps_pos_std * scale_ * rng.normal(),
                gps_pos_std * 1.25 * scale_ * rng.normal()
            };
            m.vel = true_vel + Vec3{
                gps_vel_std * scale_ * rng.normal(),
                gps_vel_std * scale_ * rng.normal(),
                gps_vel_std * 1.1 * scale_ * rng.normal()
            };
        }
        return m;
    }

    AltMeasurement sample_altimeter(double true_alt, Rng& rng) noexcept {
        AltMeasurement m{};
        // 50 Hz radar altimeter update (every 10 ticks)
        if ((tick_ % 10) == 0 && true_alt < 2500.0) {
            m.valid = true;
            m.altitude = std::max(0.0, true_alt + alt_std * scale_ * rng.normal());
        }
        ++tick_;
        return m;
    }

private:
    double scale_ = 1.0;
    std::uint64_t tick_ = 0;
};

} // namespace hoverslam
