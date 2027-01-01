// ============================================================================
// Standalone C++20 Nanosecond Latency & Zero-Heap Benchmark Suite
// - Overrides global operator new/delete to assert 0 bytes allocated
// - Runs 1,000,000 closed-loop 500 Hz step(0.002) cycles
// - Reports mean / p99 / p99.9 latency (ns), throughput (Hz), and footprint
// ============================================================================

#include "hoverslam/sim.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <vector>

namespace {
std::atomic<bool> g_track_allocs{false};
std::atomic<std::size_t> g_alloc_count{0};
std::atomic<std::size_t> g_alloc_bytes{0};
} // namespace

void* operator new(std::size_t size) {
    if (g_track_allocs.load(std::memory_order_relaxed)) {
        g_alloc_count.fetch_add(1, std::memory_order_relaxed);
        g_alloc_bytes.fetch_add(size, std::memory_order_relaxed);
    }
    if (void* ptr = std::malloc(size ? size : 1)) return ptr;
    throw std::bad_alloc();
}
void operator delete(void* ptr) noexcept { std::free(ptr); }
void operator delete(void* ptr, std::size_t) noexcept { std::free(ptr); }

int main() {
    using namespace hoverslam;

    constexpr std::size_t kSamples = 1'000'000;
    // Pre-allocate latency sample buffer BEFORE enabling allocation trap
    std::vector<std::uint32_t> latencies_ns(kSamples, 0);

    Simulator sim;
    ScenarioConfig cfg{};
    cfg.seed = 4821ULL;
    cfg.gps_dropout = true;
    sim.reset(cfg, GuidanceMode::MPC_HOVERSLAM);

    // Warm-up caches
    for (int i = 0; i < 5000; ++i) {
        if (sim.truth.grounded) sim.reset(cfg, GuidanceMode::MPC_HOVERSLAM);
        sim.step();
    }

    // Zero-allocation hot loop measurement
    g_alloc_count.store(0);
    g_alloc_bytes.store(0);
    g_track_allocs.store(true);

    const auto wall_t0 = std::chrono::steady_clock::now();
    for (std::size_t i = 0; i < kSamples; ++i) {
        if (sim.truth.grounded) sim.reset(cfg, GuidanceMode::MPC_HOVERSLAM);
        const auto s0 = std::chrono::steady_clock::now();
        sim.step();
        const auto s1 = std::chrono::steady_clock::now();
        latencies_ns[i] = static_cast<std::uint32_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(s1 - s0).count());
    }
    const auto wall_t1 = std::chrono::steady_clock::now();
    g_track_allocs.store(false);

    const std::size_t allocs = g_alloc_count.load();
    const std::size_t alloc_bytes = g_alloc_bytes.load();

    std::sort(latencies_ns.begin(), latencies_ns.end());
    double sum_ns = 0.0;
    for (std::uint32_t v : latencies_ns) sum_ns += static_cast<double>(v);
    const double mean_ns = sum_ns / static_cast<double>(kSamples);
    const std::uint32_t p50_ns = latencies_ns[kSamples / 2];
    const std::uint32_t p99_ns = latencies_ns[(kSamples * 99) / 100];
    const std::uint32_t p999_ns = latencies_ns[(kSamples * 999) / 1000];

    const double total_wall_s = std::chrono::duration<double>(wall_t1 - wall_t0).count();
    const double throughput_hz = static_cast<double>(kSamples) / total_wall_s;

    std::puts("## Hoverslam AI — C++20 Hot-Path Benchmark (1,000,000 Steps)\n");
    std::puts("| Metric | Measured Value |");
    std::puts("| :--- | :--- |");
    std::printf("| Hot-Path Heap Allocations (`operator new`) | **%zu allocs (%zu bytes)** |\n", allocs, alloc_bytes);
    std::printf("| Mean Single-Step Latency | %.1f ns/step (%.2f µs) |\n", mean_ns, mean_ns / 1000.0);
    std::printf("| p50 / p99 / p99.9 Latency | %u ns / %u ns / %u ns |\n", p50_ns, p99_ns, p999_ns);
    std::printf("| Deterministic Max Throughput | %.0f Hz (%.1fx real-time @ 500 Hz) |\n",
                throughput_hz, throughput_hz / 500.0);
    std::printf("| `sizeof(Simulator)` Stack Footprint | %zu bytes |\n", sizeof(Simulator));
    std::printf("| `sizeof(ErrorStateEKF)` (15x15 Joseph) | %zu bytes |\n", sizeof(ErrorStateEKF));
    std::printf("| `sizeof(RocketState)` | %zu bytes |\n", sizeof(RocketState));

    if (allocs != 0 || alloc_bytes != 0) {
        std::puts("\nFAIL: Dynamic heap allocation detected inside step(dt) hot path!");
        return 1;
    }
    std::puts("\nPASS: Zero-allocation real-time determinism verified.");
    return 0;
}
