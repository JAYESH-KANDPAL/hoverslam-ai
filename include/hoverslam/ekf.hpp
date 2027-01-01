#pragma once

#include "hoverslam/math.hpp"
#include "hoverslam/sensors.hpp"

namespace hoverslam {

// ============================================================================
// 15-State Error-State Extended Kalman Filter (ES-EKF)
// Error state vector dx in R^15:
//   [0..2]   dp   : position error (m, world ENU)
//   [3..5]   dv   : velocity error (m/s, world ENU)
//   [6..8]   dth  : attitude error (rad, body axis-angle)
//   [9..11]  dba  : accelerometer bias error (m/s^2)
//   [12..14] dbg  : gyroscope bias error (rad/s)
//
// Uses Joseph-form covariance update P = (I - KH)P(I - KH)^T + KRK^T
// for guaranteed symmetry and positive semi-definiteness.
// 100% stack-allocated, zero heap allocations.
// ============================================================================
class ErrorStateEKF {
public:
    static constexpr std::size_t N = 15;

    // Nominal estimated state
    Vec3 pos{};
    Vec3 vel{};
    Quat quat = Quat::identity();
    Vec3 accel_bias{};
    Vec3 gyro_bias{};

    // 15x15 error covariance matrix
    Mat<N, N> P{};

    // Live diagnostics for telemetry
    double last_nis = 0.0;
    double last_kalman_gain_norm = 0.0;
    double sigma_pos = 0.0;
    double sigma_vel = 0.0;
    double sigma_att_deg = 0.0;

    void reset(const Vec3& init_pos, const Vec3& init_vel, const Quat& init_quat) noexcept {
        pos = init_pos;
        vel = init_vel;
        quat = init_quat.normalized();
        accel_bias = {};
        gyro_bias = {};

        P = Mat<N, N>::zero();
        for (std::size_t i = 0; i < 3; ++i) {
            P(i, i) = 4.0;         // pos variance (2 m)^2
            P(i + 3, i + 3) = 0.5; // vel variance
            P(i + 6, i + 6) = 0.01; // att variance (~5.7 deg)^2
            P(i + 9, i + 9) = 0.04; // accel bias variance
            P(i + 12, i + 12) = 1e-4; // gyro bias variance
        }
        last_nis = 0.0;
        last_kalman_gain_norm = 0.0;
        update_sigmas();
    }

    // 500 Hz IMU strapdown prediction
    void predict(const ImuMeasurement& imu, double dt) noexcept {
        const Vec3 acc_unbiased = imu.accel - accel_bias;
        const Vec3 gyro_unbiased = imu.gyro - gyro_bias;

        const Mat3 R = quat.to_mat3();
        const Vec3 grav{0.0, 0.0, -kG0};
        const Vec3 acc_world = mat3_vec(R, acc_unbiased) + grav;

        // Nominal state propagation (midpoint attitude)
        pos += vel * dt + acc_world * (0.5 * dt * dt);
        vel += acc_world * dt;
        quat = (quat * Quat::from_rotvec(gyro_unbiased * dt)).normalized();

        // Linearized error-state transition matrix F = I + Fc * dt
        Mat<N, N> F = Mat<N, N>::identity();
        F.set_block3(0, 3, Mat3::identity() * dt);
        F.set_block3(3, 6, mat_mul(R, skew(acc_unbiased)) * (-dt));
        F.set_block3(3, 9, R * (-dt));
        F.set_block3(6, 6, Mat3::identity() - skew(gyro_unbiased) * dt);
        F.set_block3(6, 12, Mat3::identity() * (-dt));

        // Propagate covariance: P = F * P * F^T + Q
        const Mat<N, N> FP = mat_mul(F, P);
        P = mat_mul(FP, F.transpose());

        const double dt2 = dt * dt;
        const double q_vel = 0.18 * 0.18 * dt2;
        const double q_att = 0.005 * 0.005 * dt2;
        const double q_ba  = 0.003 * 0.003 * dt;
        const double q_bg  = 0.00025 * 0.00025 * dt;
        for (std::size_t i = 0; i < 3; ++i) {
            P(i + 3, i + 3) += q_vel;
            P(i + 6, i + 6) += q_att;
            P(i + 9, i + 9) += q_ba;
            P(i + 12, i + 12) += q_bg;
        }
        P.symmetrize();
        update_sigmas();
    }

    // 10 Hz GPS position + velocity measurement update (M = 6)
    void update_gps(const GpsMeasurement& gps) noexcept {
        if (!gps.valid) return;
        constexpr std::size_t M = 6;

        Mat<M, N> H = Mat<M, N>::zero();
        for (std::size_t i = 0; i < M; ++i) H(i, i) = 1.0;

        Mat<M, M> R = Mat<M, M>::zero();
        const double pv = 1.8 * 1.8;
        const double vv = 0.4 * 0.4;
        R(0, 0) = pv; R(1, 1) = pv; R(2, 2) = pv * 1.5;
        R(3, 3) = vv; R(4, 4) = vv; R(5, 5) = vv * 1.2;

        std::array<double, M> y{
            gps.pos.x - pos.x, gps.pos.y - pos.y, gps.pos.z - pos.z,
            gps.vel.x - vel.x, gps.vel.y - vel.y, gps.vel.z - vel.z
        };

        apply_update<M>(H, R, y);
    }

    // 50 Hz Radar Altimeter (AGL) measurement update (M = 1)
    void update_altimeter(const AltMeasurement& alt) noexcept {
        if (!alt.valid) return;
        constexpr std::size_t M = 1;

        Mat<M, N> H = Mat<M, N>::zero();
        H(0, 2) = 1.0;

        Mat<M, M> R = Mat<M, M>::zero();
        R(0, 0) = 0.5 * 0.5;

        std::array<double, M> y{alt.altitude - pos.z};
        apply_update<M>(H, R, y);
    }

private:
    template <std::size_t M>
    void apply_update(const Mat<M, N>& H, const Mat<M, M>& R, const std::array<double, M>& y) noexcept {
        const Mat<N, M> Ht = H.transpose();
        const Mat<M, N> HP = mat_mul(H, P);
        Mat<M, M> S = mat_mul(HP, Ht) + R;

        Mat<M, M> S_inv{};
        if (!invert_mat(S, S_inv)) return;

        // Kalman gain K = P * H^T * S^-1
        const Mat<N, M> PHt = mat_mul(P, Ht);
        const Mat<N, M> K = mat_mul(PHt, S_inv);

        // Normalized Innovation Squared (NIS = y^T S^-1 y)
        const auto Sinv_y = mat_vec(S_inv, y);
        double nis = 0.0;
        for (std::size_t i = 0; i < M; ++i) nis += y[i] * Sinv_y[i];
        last_nis = nis;
        last_kalman_gain_norm = K.frobenius_norm();

        // Error state correction dx = K * y
        const auto dx = mat_vec(K, y);
        pos += {dx[0], dx[1], dx[2]};
        vel += {dx[3], dx[4], dx[5]};
        quat = (quat * Quat::from_rotvec({dx[6], dx[7], dx[8]})).normalized();
        accel_bias += {dx[9], dx[10], dx[11]};
        gyro_bias += {dx[12], dx[13], dx[14]};

        // Joseph-form covariance update: P = (I - KH)P(I - KH)^T + KRK^T
        const Mat<N, N> I_KH = Mat<N, N>::identity() - mat_mul(K, H);
        const Mat<N, N> term1 = mat_mul(mat_mul(I_KH, P), I_KH.transpose());
        const Mat<N, N> term2 = mat_mul(mat_mul(K, R), K.transpose());
        P = term1 + term2;
        P.symmetrize();
        update_sigmas();
    }

    void update_sigmas() noexcept {
        sigma_pos = std::sqrt(std::max(0.0, P(0, 0) + P(1, 1) + P(2, 2)));
        sigma_vel = std::sqrt(std::max(0.0, P(3, 3) + P(4, 4) + P(5, 5)));
        sigma_att_deg = std::sqrt(std::max(0.0, P(6, 6) + P(7, 7) + P(8, 8))) * kRad2Deg;
    }
};

} // namespace hoverslam
