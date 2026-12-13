#pragma once

#include "simulate/simulation.h"
#include "simulate/keyboard.h"

#include "g1/deploy.h"
#include <chrono>
#include <mutex>
#include <random>

struct GLFWwindow;

namespace g1 {
class Viewer {
public:
    explicit Viewer(const mjModel* model, const Deployment& config, bool motion_demo = false, bool unitree = false);
    ~Viewer();
    Viewer(const Viewer&) = delete;
    Viewer& operator=(const Viewer&) = delete;

    bool poll();
    Input controls(Mode mode, Simulation& sim, std::mutex& sim_mutex);
    void render(const Simulation& sim, std::mutex& sim_mutex, Mode mode, bool interactive,
                const char* status = nullptr);

private:
    const mjModel* model_;
    const Deployment& config_;
    const bool motion_demo_, unitree_;
    std::string motion_help_;
    GLFWwindow* window_ = nullptr;
    mjvCamera camera_{};
    mjvOption options_{};
    mjvScene scene_{};
    mjrContext context_{};
    std::array<std::chrono::steady_clock::time_point, 3> key_until_{};
    std::vector<std::chrono::steady_clock::time_point> motion_until_;
    int transfer_key_ = 0;
    unsigned push_count_ = 0;
    std::mt19937 random_{std::random_device{}()};
    bool center_stick_ = false;
    KeyboardVelocity keyboard_;
    Twist command_{};
    double mouse_x_ = 0, mouse_y_ = 0;
};
}  // namespace g1
