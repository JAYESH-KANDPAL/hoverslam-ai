// Desktop OpenGL 3.3 + Dear ImGui visual runner for Hoverslam AI.
// Build with: cmake -B build -DHOVERSLAM_BUILD_GUI=ON && cmake --build build
// For zero-dependency headless verification, build target `hoverslam_bench`.

#include "hoverslam/sim.hpp"

#include <cstdio>

#if defined(HOVERSLAM_HAS_GUI)
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#endif

int main() {
    using namespace hoverslam;

    Simulator sim;
    ScenarioConfig cfg{};
    sim.reset(cfg, GuidanceMode::MPC_HOVERSLAM);

#if !defined(HOVERSLAM_HAS_GUI)
    std::puts("[Hoverslam AI] Built without OpenGL/ImGui GUI; running headless landing trace.");
    int tick = 0;
    while (!sim.truth.grounded && tick < 25000) {
        sim.step();
        if (tick % 500 == 0) {
            const double ekf_err = (sim.ekf.pos - sim.truth.pos).norm();
            std::printf("t=%5.1fs | phase=%-15s | alt=%7.1fm | vz=%6.1fm/s | fuel=%6.0fkg | th=%3.0f%% | ekf_err=%.2fm\n",
                        sim.truth.time,
                        phase_name(sim.phase),
                        sim.truth.pos.z,
                        sim.truth.vel.z,
                        sim.truth.fuel_mass,
                        sim.truth.act.throttle * 100.0,
                        ekf_err);
        }
        ++tick;
    }
    std::printf("RESULT: %s | pos_err=%.2fm | vz=%.2fm/s | vh=%.2fm/s | tilt=%.2f deg | fuel=%.0fkg\n",
                sim.result.success ? "SAFE LANDING" : "CRASH",
                sim.result.touchdown_pos_err,
                sim.result.touchdown_vz,
                sim.result.touchdown_vh,
                sim.result.touchdown_tilt_deg,
                sim.result.fuel_remaining);
    return 0;
#else
    if (!glfwInit()) return 1;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    GLFWwindow* window = glfwCreateWindow(1440, 860, "Hoverslam AI :: 6-DOF Rocket Landing Engine", nullptr, nullptr);
    if (!window) { glfwTerminate(); return 1; }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    bool paused = false;
    int substeps_per_frame = 8; // ~480 Hz at 60 FPS

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        if (!paused) {
            for (int i = 0; i < substeps_per_frame; ++i) sim.step();
        }

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        ImGui::Begin("Hoverslam AI :: Live Telemetry");
        ImGui::Text("Phase: %s", phase_name(sim.phase));
        ImGui::Text("Time: %.2f s", sim.truth.time);
        ImGui::Separator();
        ImGui::Text("Alt (AGL): %.2f m", sim.truth.pos.z);
        ImGui::Text("Range: %.2f m", std::hypot(sim.truth.pos.x, sim.truth.pos.y));
        ImGui::Text("Vz: %.2f m/s | Vh: %.2f m/s", sim.truth.vel.z, std::hypot(sim.truth.vel.x, sim.truth.vel.y));
        ImGui::Text("Fuel: %.1f kg | mdot: %.1f kg/s", sim.truth.fuel_mass, sim.truth.mdot);
        ImGui::Text("Throttle: %.1f%% | TWR: %.2f", sim.truth.act.throttle * 100.0, sim.truth.twr);
        ImGui::Text("q_dyn: %.0f Pa | Aero Auth: %.0f%%", sim.truth.dynamic_pressure, sim.ctrl.telem.aero_authority * 100.0);
        ImGui::Separator();
        ImGui::Text("EKF Pos Err: %.2f m | 1-sig: %.2f m", (sim.ekf.pos - sim.truth.pos).norm(), sim.ekf.sigma_pos);
        ImGui::Text("EKF Vel Err: %.2f m/s | NIS: %.2f", (sim.ekf.vel - sim.truth.vel).norm(), sim.ekf.last_nis);
        ImGui::Text("Suicide Burn Alt: %.1f m | t_go: %.2f s", sim.ctrl.telem.z_burn, sim.ctrl.telem.t_go);
        ImGui::Text("MPC Cost J: %.1f", sim.ctrl.telem.mpc_cost);
        ImGui::Separator();
        if (ImGui::Button(paused ? "Resume" : "Pause")) paused = !paused;
        ImGui::SameLine();
        if (ImGui::Button("Reset")) sim.reset(cfg, GuidanceMode::MPC_HOVERSLAM);
        ImGui::End();

        glClearColor(0.03f, 0.05f, 0.09f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
#endif
}
