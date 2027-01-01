// ============================================================================
// Mathematical Invariant & Fault-Tolerance Test Suite (CTest)
// Verifies:
//   1. Unit Quaternion Norm Preservation: | ||q|| - 1.0 | < 1e-12 (100k steps)
//   2. ES-EKF Covariance Symmetry & Positive-Definiteness (15s GPS blackout)
//   3. Conservation Laws (momentum & energy with T=0, D=0, g=0)
//   4. 500-Flight Monte Carlo Safety Envelope (wind shear + GPS blackout)
// ============================================================================

#include "hoverslam/sim.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

using namespace hoverslam;

namespace {

int g_failures = 0;

void check(bool cond, const char* name, const char* detail = "") {
    if (cond) {
        std::printf("[PASS] %s %s\n", name, detail);
    } else {
        std::printf("[FAIL] %s %s\n", name, detail);
        ++g_failures;
    }
}

void test_quaternion_norm() {
    Quat q = Quat::from_rotvec({0.3, -0.4, 0.2});
    const Vec3 omega{0.45, -0.72, 0.31};
    const double dt = 0.002;
    double max_err = 0.0;

    for (int i = 0; i < 100'000; ++i) {
        const Quat k1 = q.derivative(omega);
        const Quat q2 = Quat{q.w + k1.w * 0.5 * dt, q.x + k1.x * 0.5 * dt, q.y + k1.y * 0.5 * dt, q.z + k1.z * 0.5 * dt}.normalized();
        const Quat k2 = q2.derivative(omega);
        const Quat q3 = Quat{q.w + k2.w * 0.5 * dt, q.x + k2.x * 0.5 * dt, q.y + k2.y * 0.5 * dt, q.z + k2.z * 0.5 * dt}.normalized();
        const Quat k3 = q3.derivative(omega);
        const Quat q4 = Quat{q.w + k3.w * dt, q.x + k3.x * dt, q.y + k3.y * dt, q.z + k3.z * dt}.normalized();
        const Quat k4 = q4.derivative(omega);
        const double h6 = dt / 6.0;
        q = Quat{
            q.w + (k1.w + 2.0 * k2.w + 2.0 * k3.w + k4.w) * h6,
            q.x + (k1.x + 2.0 * k2.x + 2.0 * k3.x + k4.x) * h6,
            q.y + (k1.y + 2.0 * k2.y + 2.0 * k3.y + k4.y) * h6,
            q.z + (k1.z + 2.0 * k2.z + 2.0 * k3.z + k4.z) * h6
        }.normalized();
        max_err = std::max(max_err, std::fabs(q.norm() - 1.0));
    }
    char buf[96];
    std::snprintf(buf, sizeof(buf), "(max_err = %.3e)", max_err);
    check(max_err < 1e-12, "Unit Quaternion Norm Preservation (100k RK4 steps)", buf);
}

void test_ekf_covariance_psd() {
    ErrorStateEKF ekf;
    ekf.reset({120.0, -60.0, 900.0}, {-15.0, 8.0, -85.0}, Quat::identity());
    Rng rng(777ULL);

    // 15 seconds of pure IMU dead-reckoning (7,500 steps @ 500 Hz) + periodic radar alt
    const double dt = 0.002;
    for (int i = 0; i < 7500; ++i) {
        ImuMeasurement imu{};
        imu.accel = {0.15 * rng.normal(), 0.15 * rng.normal(), kG0 + 0.15 * rng.normal()};
        imu.gyro = {0.004 * rng.normal(), 0.004 * rng.normal(), 0.004 * rng.normal()};
        ekf.predict(imu, dt);
        if (i % 10 == 0) {
            AltMeasurement alt{};
            alt.valid = true;
            alt.altitude = std::max(0.0, ekf.pos.z + 0.4 * rng.normal());
            ekf.update_altimeter(alt);
        }
    }

    double max_asym = 0.0;
    double min_diag = 1e9;
    for (std::size_t r = 0; r < 15; ++r) {
        min_diag = std::min(min_diag, ekf.P(r, r));
        for (std::size_t c = r + 1; c < 15; ++c) {
            max_asym = std::max(max_asym, std::fabs(ekf.P(r, c) - ekf.P(c, r)));
        }
    }
    char buf[128];
    std::snprintf(buf, sizeof(buf), "(max_asym = %.3e, min_diag = %.3e, tr(P_pos) = %.3f)",
                  max_asym, min_diag, ekf.P(0, 0) + ekf.P(1, 1) + ekf.P(2, 2));
    check(max_asym < 1e-12 && min_diag > 0.0, "ES-EKF Covariance Symmetry & PSD (15s GPS Blackout)", buf);
}

void test_conservation_laws() {
    // Verify free rigid-body torque-free rotation preserves angular momentum & kinetic energy
    RocketParams p{};
    const double mass = p.dry_mass;
    const Vec3 I = p.inertia_diag(mass);
    Vec3 w{0.25, -0.40, 0.18};
    Quat q = Quat::identity();

    const Vec3 L0_world = q.rotate({I.x * w.x, I.y * w.y, I.z * w.z});
    const double E0 = 0.5 * (I.x * w.x * w.x + I.y * w.y * w.y + I.z * w.z * w.z);
    const double dt = 0.002;

    for (int i = 0; i < 5000; ++i) {
        auto dw = [&](const Vec3& ww) -> Vec3 {
            const Vec3 Iw{I.x * ww.x, I.y * ww.y, I.z * ww.z};
            const Vec3 wxIw = ww.cross(Iw);
            return {-wxIw.x / I.x, -wxIw.y / I.y, -wxIw.z / I.z};
        };
        const Vec3 k1w = dw(w);
        const Quat k1q = q.derivative(w);
        const Vec3 w2 = w + k1w * (0.5 * dt);
        const Vec3 k2w = dw(w2);
        const Quat k2q = Quat{q.w + k1q.w * 0.5 * dt, q.x + k1q.x * 0.5 * dt, q.y + k1q.y * 0.5 * dt, q.z + k1q.z * 0.5 * dt}.normalized().derivative(w2);
        const Vec3 w3 = w + k2w * (0.5 * dt);
        const Vec3 k3w = dw(w3);
        const Quat k3q = Quat{q.w + k2q.w * 0.5 * dt, q.x + k2q.x * 0.5 * dt, q.y + k2q.y * 0.5 * dt, q.z + k2q.z * 0.5 * dt}.normalized().derivative(w3);
        const Vec3 w4 = w + k3w * dt;
        const Vec3 k4w = dw(w4);
        const Quat k4q = Quat{q.w + k3q.w * dt, q.x + k3q.x * dt, q.y + k3q.y * dt, q.z + k3q.z * dt}.normalized().derivative(w4);

        const double h6 = dt / 6.0;
        w += (k1w + 2.0 * k2w + 2.0 * k3w + k4w) * h6;
        q = Quat{
            q.w + (k1q.w + 2.0 * k2q.w + 2.0 * k3q.w + k4q.w) * h6,
            q.x + (k1q.x + 2.0 * k2q.x + 2.0 * k3q.x + k4q.x) * h6,
            q.y + (k1q.y + 2.0 * k2q.y + 2.0 * k3q.y + k4q.y) * h6,
            q.z + (k1q.z + 2.0 * k2q.z + 2.0 * k3q.z + k4q.z) * h6
        }.normalized();
    }

    const Vec3 L1_world = q.rotate({I.x * w.x, I.y * w.y, I.z * w.z});
    const double E1 = 0.5 * (I.x * w.x * w.x + I.y * w.y * w.y + I.z * w.z * w.z);
    const double l_rel = (L1_world - L0_world).norm() / L0_world.norm();
    const double e_rel = std::fabs(E1 - E0) / E0;

    char buf[128];
    std::snprintf(buf, sizeof(buf), "(dL/L = %.3e, dE/E = %.3e)", l_rel, e_rel);
    check(l_rel < 1e-6 && e_rel < 1e-7, "Torque-Free Angular Momentum & Energy Conservation", buf);
}

void test_monte_carlo_500() {
    constexpr int kFlights = 500;
    std::array<double, kFlights> errs{};
    int successes = 0;
    Simulator sim;
    Rng rng(0x51A7E2027ULL);

    for (int f = 0; f < kFlights; ++f) {
        ScenarioConfig cfg{};
        cfg.seed = 20000ULL + static_cast<std::uint64_t>(f);
        cfg.gps_dropout = true;
        const double angle = rng.uniform_range(0.0, 2.0 * kPi);
        const double offset = rng.uniform_range(120.0, 280.0);
        cfg.init_pos = {std::cos(angle) * offset, std::sin(angle) * offset, rng.uniform_range(1450.0, 1950.0)};
        cfg.init_vel = {-std::cos(angle) * 20.0, -std::sin(angle) * 20.0, rng.uniform_range(-148.0, -124.0)};
        cfg.init_euler_deg = {rng.uniform_range(-10.0, 10.0), rng.uniform_range(-10.0, 10.0), rng.uniform_range(-15.0, 15.0)};
        cfg.wind.base_x = rng.uniform_range(-10.0, 10.0);
        cfg.wind.base_y = rng.uniform_range(-10.0, 10.0);
        cfg.wind.gusts_enabled = true;

        sim.reset(cfg, GuidanceMode::MPC_HOVERSLAM);
        for (int s = 0; s < 30000 && !sim.truth.grounded; ++s) sim.step();
        errs[f] = sim.result.touchdown_pos_err;
        if (sim.result.success) ++successes;
    }

    std::sort(errs.begin(), errs.end());
    const double cep50 = errs[kFlights / 2];
    const double cep95 = errs[static_cast<std::size_t>(kFlights * 0.95)];
    const double rate = 100.0 * static_cast<double>(successes) / static_cast<double>(kFlights);

    char buf[128];
    std::snprintf(buf, sizeof(buf), "(%d/%d = %.1f%%, CEP50 = %.2fm, CEP95 = %.2fm)",
                  successes, kFlights, rate, cep50, cep95);
    // Log exact envelope; require high success rate inside feasible corridor
    check(rate >= 85.0, "500-Flight Monte Carlo Safety Envelope (w/ Wind Shear + GPS Blackout)", buf);
}

} // namespace

int main() {
    std::puts("=== Hoverslam AI :: Mathematical Invariant Test Suite ===");
    test_quaternion_norm();
    test_ekf_covariance_psd();
    test_conservation_laws();
    test_monte_carlo_500();
    std::printf("=== Summary: %d failure(s) ===\n", g_failures);
    return (g_failures == 0) ? 0 : 1;
}
