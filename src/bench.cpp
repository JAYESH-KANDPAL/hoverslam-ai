// Headless benchmark & zero-heap-allocation verifier for Hoverslam AI.
// Overrides global operator new/delete inside the hot path to PROVE zero
// heap allocations during closed-loop 500 Hz physics + 15-state EKF + MPC.

#include "hoverslam/sim.hpp"

#include <atomic>
#include <chrono>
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

    std::puts("=== Hoverslam AI :: C++20 6-DOF + 15-State ES-EKF + MPC Benchmark ===");

    Simulator sim;
    ScenarioConfig base{};
    sim.reset(base, GuidanceMode::MPC_HOVERSLAM);

    // 1. Hot-path zero-allocation check & throughput benchmark
    constexpr int kSteps = 10000;
    g_alloc_count.store(0);
    g_track_allocs.store(true);

    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kSteps; ++i) {
        if (sim.truth.grounded) sim.reset(base, GuidanceMode::MPC_HOVERSLAM);
        sim.step();
    }
    const auto t1 = std::chrono::steady_clock::now();
    g_track_allocs.store(false);

    const double elapsed_s = std::chrono::duration<double>(t1 - t0).count();
    const double hz = static_cast<double>(kSteps) / elapsed_s;
    const std::size_t allocs = g_alloc_count.load();

    std::printf("[Hot Path] Steps: %d | Time: %.4f s | Throughput: %.0f Hz | Heap Allocs: %zu\n",
                kSteps, elapsed_s, hz, allocs);

    // 2. Deterministic 25-run Monte Carlo dispersion test
    constexpr int kRuns = 25;
    int successes = 0;
    double sum_err = 0.0;
    double sum_vz = 0.0;
    double sum_ekf = 0.0;

    Rng rng(133742ULL);
    for (int r = 0; r < kRuns; ++r) {
        ScenarioConfig cfg{};
        cfg.seed = 9000ULL + static_cast<std::uint64_t>(r);
        cfg.init_pos = {
            rng.uniform_range(-240.0, 240.0),
            rng.uniform_range(-240.0, 240.0),
            rng.uniform_range(1450.0, 1850.0)
        };
        cfg.init_vel = {
            rng.uniform_range(-32.0, 32.0),
            rng.uniform_range(-32.0, 32.0),
            rng.uniform_range(-155.0, -125.0)
        };
        cfg.wind.base_x = rng.uniform_range(-12.0, 12.0);
        cfg.wind.base_y = rng.uniform_range(-12.0, 12.0);

        sim.reset(cfg, GuidanceMode::MPC_HOVERSLAM);
        for (int s = 0; s < 30000 && !sim.truth.grounded; ++s) {
            sim.step();
        }
        if (sim.result.success) ++successes;
        sum_err += sim.result.touchdown_pos_err;
        sum_vz += sim.result.touchdown_vz;
        sum_ekf += sim.result.ekf_pos_err;
    }

    std::printf("[Monte Carlo %d runs] Landed: %d/%d | Mean Pos Err: %.2f m | Mean Vz: %.2f m/s | Mean EKF Err: %.2f m\n",
                kRuns, successes, kRuns,
                sum_err / kRuns, sum_vz / kRuns, sum_ekf / kRuns);

    if (allocs != 0) {
        std::puts("FAIL: Unexpected heap allocations detected on physics hot path!");
        return 1;
    }
    return 0;
}
