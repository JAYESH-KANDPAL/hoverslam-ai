// Standalone C++20 systems benchmark for Hoverslam AI.
// Measures single-threaded step latency (ns/step), throughput (Hz),
// zero-allocation hot-path guarantee, exact memory footprint (bytes),
// and 1,000-flight deterministic Monte Carlo CEP50/CEP95 accuracy.

#include "hoverslam/sim.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <new>

namespace {
std::atomic<bool> g_track_allocs{false};
std::atomic<std::size_t> g_alloc_count{0};
} // namespace

void* operator new(std::size_t size) {
    if (g_track_allocs.load(std::memory_order_relaxed)) {
        g_alloc_count.fetch_add(1, std::memory_order_relaxed);
    }
    if (void* ptr = std::malloc(size ? size : 1)) return ptr;
    throw std::bad_alloc();
}
void operator delete(void* ptr) noexcept { std::free(ptr); }
void operator delete(void* ptr, std::size_t) noexcept { std::free(ptr); }

int main() {
    using namespace hoverslam;

    Simulator sim;
    ScenarioConfig base{};
    base.gps_dropout = true;
    sim.reset(base, GuidanceMode::MPC_HOVERSLAM);

    // Warm-up
    for (int i = 0; i < 1000; ++i) {
        if (sim.truth.grounded) sim.reset(base, GuidanceMode::MPC_HOVERSLAM);
        sim.step();
    }

    // 1. Hot-path latency & zero-heap-allocation proof
    constexpr int kSteps = 50000;
    g_alloc_count.store(0);
    g_track_allocs.store(true);

    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kSteps; ++i) {
        if (sim.truth.grounded) sim.reset(base, GuidanceMode::MPC_HOVERSLAM);
        sim.step();
    }
    const auto t1 = std::chrono::steady_clock::now();
    g_track_allocs.store(false);

    const double elapsed_ns = std::chrono::duration<double, std::nano>(t1 - t0).count();
    const double ns_per_step = elapsed_ns / static_cast<double>(kSteps);
    const double hz = 1e9 / ns_per_step;
    const std::size_t allocs = g_alloc_count.load();

    // 2. Deterministic 1,000-flight Monte Carlo CEP50 / CEP95
    constexpr int kFlights = 1000;
    std::array<double, kFlights> pos_errs{};
    int successes = 0;
    double sum_vz = 0.0;
    double sum_ekf = 0.0;

    Rng rng(0xC0FFEE2027ULL);
    for (int f = 0; f < kFlights; ++f) {
        ScenarioConfig cfg{};
        cfg.seed = 10000ULL + static_cast<std::uint64_t>(f);
        cfg.gps_dropout = true;
        cfg.init_pos = {
            rng.uniform_range(-220.0, 220.0),
            rng.uniform_range(-220.0, 220.0),
            rng.uniform_range(1450.0, 1850.0)
        };
        cfg.init_vel = {
            rng.uniform_range(-28.0, 28.0),
            rng.uniform_range(-28.0, 28.0),
            rng.uniform_range(-152.0, -124.0)
        };
        cfg.wind.base_x = rng.uniform_range(-12.0, 12.0);
        cfg.wind.base_y = rng.uniform_range(-12.0, 12.0);
        cfg.wind.gusts_enabled = true;

        sim.reset(cfg, GuidanceMode::MPC_HOVERSLAM);
        for (int s = 0; s < 30000 && !sim.truth.grounded; ++s) {
            sim.step();
        }
        pos_errs[f] = sim.result.touchdown_pos_err;
        if (sim.result.success) ++successes;
        sum_vz += sim.result.touchdown_vz;
        sum_ekf += sim.result.ekf_pos_err;
    }

    std::sort(pos_errs.begin(), pos_errs.end());
    const double cep50 = pos_errs[kFlights / 2];
    const double cep95 = pos_errs[static_cast<std::size_t>(kFlights * 0.95)];

    std::puts("| Metric | Measured Value |");
    std::puts("| :--- | :--- |");
    std::printf("| Physics + ES-EKF + MPC Latency | %.1f ns/step |\n", ns_per_step);
    std::printf("| Single-Threaded Throughput | %.0f Hz |\n", hz);
    std::printf("| Hot-Path Heap Allocations (`operator new`) | %zu allocs |\n", allocs);
    std::printf("| `sizeof(Simulator)` Stack Footprint | %zu bytes |\n", sizeof(Simulator));
    std::printf("| `sizeof(ErrorStateEKF)` (15x15 Joseph-Form) | %zu bytes |\n", sizeof(ErrorStateEKF));
    std::printf("| 1,000-Flight Success Rate (w/ GPS Blackout) | %d / %d (%.1f%%) |\n",
                successes, kFlights, 100.0 * successes / kFlights);
    std::printf("| Landing Accuracy CEP50 / CEP95 | %.2f m / %.2f m |\n", cep50, cep95);
    std::printf("| Mean Touchdown Vertical Speed ($V_z$) | %.2f m/s |\n", sum_vz / kFlights);
    std::printf("| Mean Terminal ES-EKF Position Error | %.2f m |\n", sum_ekf / kFlights);

    return (allocs == 0) ? 0 : 1;
}
