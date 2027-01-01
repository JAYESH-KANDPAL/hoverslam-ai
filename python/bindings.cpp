#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "hoverslam/sim.hpp"

#include <array>

namespace py = pybind11;
using namespace hoverslam;

// Lightweight Gymnasium-style wrapper around the zero-allocation C++20 engine
// for training PPO / SAC policies directly at 500 Hz.
class PyHoverslamEnv {
public:
    PyHoverslamEnv() { reset(20270101ULL); }

    std::array<double, 13> reset(std::uint64_t seed) {
        ScenarioConfig cfg{};
        cfg.seed = seed;
        Rng rng(seed);
        cfg.init_pos = {rng.uniform_range(-200.0, 200.0), rng.uniform_range(-200.0, 200.0), rng.uniform_range(1300.0, 1750.0)};
        cfg.init_vel = {rng.uniform_range(-28.0, 28.0), rng.uniform_range(-28.0, 28.0), rng.uniform_range(-150.0, -120.0)};
        sim_.reset(cfg, GuidanceMode::MPC_HOVERSLAM);
        return obs();
    }

    // Action: [engine_on (>0), throttle, gimbal_x, gimbal_y, fin_x, fin_y]
    py::tuple step(const std::array<double, 6>& action, int repeat = 10) {
        ControlCmd cmd{};
        cmd.engine_on = action[0] > 0.0;
        cmd.throttle = clamp(action[1], 0.0, 1.0);
        cmd.gimbal_x = clamp(action[2], -sim_.params.max_gimbal_rad, sim_.params.max_gimbal_rad);
        cmd.gimbal_y = clamp(action[3], -sim_.params.max_gimbal_rad, sim_.params.max_gimbal_rad);
        cmd.fin_x = clamp(action[4], -sim_.params.max_fin_rad, sim_.params.max_fin_rad);
        cmd.fin_y = clamp(action[5], -sim_.params.max_fin_rad, sim_.params.max_fin_rad);

        for (int i = 0; i < repeat && !sim_.truth.grounded; ++i) {
            PhysicsEngine::step(sim_.params, sim_.scenario.wind, sim_.truth, cmd, sim_.params.dt);
        }

        const auto& s = sim_.truth;
        const double r = std::hypot(s.pos.x, s.pos.y);
        const double v = s.vel.norm();
        const double tilt = s.quat.tilt_angle();
        double reward = -0.002 * r - 0.003 * v - 0.15 * tilt - 0.0005 * s.act.throttle;
        bool done = s.grounded;
        if (done) {
            const bool ok = (r < 18.0) && (std::fabs(s.vel.z) < 4.2) && (tilt < 0.13);
            reward += ok ? 250.0 : -120.0;
        }
        return py::make_tuple(obs(), reward, done);
    }

    [[nodiscard]] std::array<double, 13> obs() const {
        const auto& s = sim_.truth;
        return {
            s.pos.x / 500.0, s.pos.y / 500.0, s.pos.z / 2000.0,
            s.vel.x / 100.0, s.vel.y / 100.0, s.vel.z / 150.0,
            s.quat.w, s.quat.x, s.quat.y, s.quat.z,
            s.omega.x, s.omega.y, s.fuel_mass / sim_.params.init_fuel_mass
        };
    }

private:
    Simulator sim_{};
};

PYBIND11_MODULE(hoverslam_rl, m) {
    m.doc() = "Hoverslam AI C++20 6-DOF Rocket Landing Engine (pybind11)";
    py::class_<PyHoverslamEnv>(m, "HoverslamEnv")
        .def(py::init<>())
        .def("reset", &PyHoverslamEnv::reset)
        .def("step", &PyHoverslamEnv::step, py::arg("action"), py::arg("repeat") = 10)
        .def("obs", &PyHoverslamEnv::obs);
}
