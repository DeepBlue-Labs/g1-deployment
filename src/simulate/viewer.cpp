#include "simulate/viewer.h"

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace g1 {
namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

float stick(float value) {
    return std::copysign(std::clamp((std::abs(value) - 0.12f) / 0.88f, 0.0f, 1.0f), value);
}
}  // namespace

Viewer::Viewer(const mjModel* model, const Deployment& config, bool motion_demo, bool unitree)
    : model_(model), config_(config), motion_demo_(motion_demo), unitree_(unitree), motion_until_(config.motions.size()),
      keyboard_(config.loco.keyboard) {
    for (const auto& slot : config.motions)
        motion_help_ += "\n" + std::string(1, slot.keyboard) + " / " + slot.gamepad + ": " + slot.name;
    if (!glfwInit()) {
        throw std::runtime_error("Cannot open a desktop display. Run locally or use sim.sh --headless.");
    }
    window_ = glfwCreateWindow(1100, 750, motion_demo ? "G1 MuJoCo - Motion Cycle" : "G1 MuJoCo",
                               nullptr, nullptr);
    if (!window_) {
        glfwTerminate();
        throw std::runtime_error("Could not create the MuJoCo OpenGL window.");
    }
    glfwMakeContextCurrent(window_);
    glfwSwapInterval(0);
    mjv_defaultCamera(&camera_);
    mjv_defaultOption(&options_);
    mjv_defaultScene(&scene_);
    mjr_defaultContext(&context_);
    mjv_makeScene(model_, &scene_, 2000);
    mjr_makeContext(model_, &context_, mjFONTSCALE_150);
    camera_.type = mjCAMERA_TRACKING;
    camera_.trackbodyid = mj_name2id(model_, mjOBJ_BODY, "pelvis");
    camera_.distance = 2.5;
    camera_.azimuth = 135;
    camera_.elevation = -22;

    glfwGetCursorPos(window_, &mouse_x_, &mouse_y_);
    glfwSetWindowUserPointer(window_, this);
    glfwSetKeyCallback(window_, [](GLFWwindow* window, int key, int, int action, int) {
        if (action != GLFW_PRESS) {
            return;
        }
        auto& view = *static_cast<Viewer*>(glfwGetWindowUserPointer(window));
        view.keyboard_.press(key);
        const auto until = Clock::now() + 150ms;
        if (key == GLFW_KEY_P) ++view.push_count_;
        if (key == GLFW_KEY_3 || key == GLFW_KEY_4) view.transfer_key_ = key;
        if (key == GLFW_KEY_1) view.key_until_[0] = until;
        if (key == GLFW_KEY_2) view.key_until_[1] = until;
        if (key == GLFW_KEY_SPACE) view.key_until_[2] = until;
        if (view.motion_demo_ && key == GLFW_KEY_L) view.key_until_[1] = until;
        for (std::size_t i = 0; i < view.config_.motions.size(); ++i) {
            if (key == view.config_.motions[i].keyboard) view.motion_until_[i] = until;
        }
        if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(window, GLFW_TRUE);
    });
    glfwSetWindowFocusCallback(window_, [](GLFWwindow* window, int focused) {
        if (!focused) {
            auto& view = *static_cast<Viewer*>(glfwGetWindowUserPointer(window));
            view.keyboard_.reset();
            view.transfer_key_ = 0;
            view.push_count_ = 0;
        }
    });
    glfwSetCursorPosCallback(window_, [](GLFWwindow* window, double x, double y) {
        auto& view = *static_cast<Viewer*>(glfwGetWindowUserPointer(window));
        const double dx = x - view.mouse_x_, dy = y - view.mouse_y_;
        view.mouse_x_ = x;
        view.mouse_y_ = y;
        if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) {
            int height;
            glfwGetWindowSize(window, nullptr, &height);
            if (height > 0) {
                mjv_moveCamera(view.model_, mjMOUSE_ROTATE_V, dx / height, dy / height,
                               &view.scene_, &view.camera_);
            }
        }
    });
    glfwSetScrollCallback(window_, [](GLFWwindow* window, double, double y) {
        auto& view = *static_cast<Viewer*>(glfwGetWindowUserPointer(window));
        mjv_moveCamera(view.model_, mjMOUSE_ZOOM, 0, -0.06 * y, &view.scene_, &view.camera_);
    });
}

Viewer::~Viewer() {
    mjr_freeContext(&context_);
    mjv_freeScene(&scene_);
    glfwDestroyWindow(window_);
    glfwTerminate();
}

bool Viewer::poll() {
    glfwPollEvents();
    return !glfwWindowShouldClose(window_);
}

Input Viewer::controls(Mode mode, Simulation& sim, std::mutex& sim_mutex) {
    const auto now = Clock::now();
    if (!glfwGetWindowAttrib(window_, GLFW_FOCUSED)) {
        keyboard_.reset();
        transfer_key_ = 0;
        push_count_ = 0;
        command_ = {};
        return {};
    }
    if (mode == Mode::passive || mode == Mode::fix_stand || mode == Mode::unitree_stand) keyboard_.reset();
    Input result{now < key_until_[0], now < key_until_[1], now < key_until_[2], keyboard_.velocity()};
    result.takeover = transfer_key_ == GLFW_KEY_3;
    result.give_back = transfer_key_ == GLFW_KEY_4;
    transfer_key_ = 0;
    for (std::size_t i = 0; i < motion_until_.size(); ++i) {
        if (now < motion_until_[i]) result.motion_slot = static_cast<int>(i);
    }
    Twist joystick{};
    for (int device = GLFW_JOYSTICK_1; device <= GLFW_JOYSTICK_LAST; ++device) {
        GLFWgamepadstate pad{};
        if (!glfwGetGamepadState(device, &pad)) {
            continue;
        }
        const bool lt = pad.axes[GLFW_GAMEPAD_AXIS_LEFT_TRIGGER] > 0.2f;
        const bool rt = pad.axes[GLFW_GAMEPAD_AXIS_RIGHT_TRIGGER] > 0.2f;
        result.stand |= lt && pad.buttons[GLFW_GAMEPAD_BUTTON_DPAD_UP];
        result.walk |= rt && pad.buttons[GLFW_GAMEPAD_BUTTON_A];
        result.stop |= lt && pad.buttons[GLFW_GAMEPAD_BUTTON_B];
        result.takeover |= rt && pad.buttons[GLFW_GAMEPAD_BUTTON_DPAD_RIGHT];
        result.give_back |= rt && pad.buttons[GLFW_GAMEPAD_BUTTON_DPAD_LEFT];
        using namespace buttons;
        uint16_t mask = (lt ? l2 : 0) | (rt ? r2 : 0);
        if (pad.buttons[GLFW_GAMEPAD_BUTTON_X]) mask |= x;
        if (pad.buttons[GLFW_GAMEPAD_BUTTON_Y]) mask |= y;
        if (pad.buttons[GLFW_GAMEPAD_BUTTON_A]) mask |= a;
        if (pad.buttons[GLFW_GAMEPAD_BUTTON_B]) mask |= b;
        if (result.motion_slot < 0) result.motion_slot = config_.gamepad_slot(mask);
        const float vx = -stick(pad.axes[GLFW_GAMEPAD_AXIS_LEFT_Y]);
        joystick = {vx * (vx >= 0 ? joystick_limits.forward : joystick_limits.backward),
                    -joystick_limits.lateral * stick(pad.axes[GLFW_GAMEPAD_AXIS_LEFT_X]),
                    -joystick_limits.yaw * stick(pad.axes[GLFW_GAMEPAD_AXIS_RIGHT_X])};
        break;
    }
    const bool walking = mode == Mode::locomotion || mode == Mode::unitree_velocity;
    const bool motion = mode == Mode::motion_demo || (walking && result.motion_slot >= 0);
    if (motion) center_stick_ = true;
    else if (joystick == Twist{}) center_stick_ = false;
    if (result.stop || motion) {
        keyboard_.reset();
        result.velocity = {};
    } else if (!center_stick_ && result.velocity == Twist{}) {
        result.velocity = joystick;
    }
    command_ = result.velocity;
    if (mode != Mode::passive && mode != Mode::fix_stand && !result.stop) {
        std::uniform_real_distribution<double> angle(0, 2 * mjPI);
        for (unsigned i = 0; i < push_count_; ++i) {
            const double direction = angle(random_);
            {
                const std::lock_guard<std::mutex> lock(sim_mutex);
                sim.push(direction);
            }
            std::printf("Push: %.1f N s, world heading %.1f deg\n", Simulation::push_impulse, direction * 180 / mjPI);
        }
    }
    push_count_ = 0;
    return result;
}

void Viewer::render(const Simulation& sim, std::mutex& sim_mutex, Mode mode, bool interactive,
                    const char* status) {
    int width, height;
    glfwGetFramebufferSize(window_, &width, &height);
    if (width == 0 || height == 0) {
        return;
    }
    const mjrRect viewport{0, 0, width, height};
    {
        const std::lock_guard<std::mutex> lock(sim_mutex);
        sim.update_scene(options_, camera_, scene_);
    }
    mjr_render(viewport, &scene_, &context_);
    const char* state = mode == Mode::motion_demo ? "Motion playing" :
                        mode == Mode::locomotion ? (motion_demo_ ? "Locomotion" : "Velocity") :
                        mode == Mode::fix_stand ? "FixStand" : "Passive";
    const char* help = unitree_ ?
        "1: Get up   2: SAC walk   3: User   4: SAC walk\n3 / 4: Keep speed   Motion: Zero   P: Push\nWASD / QE: Step   0: Zero   Space: Reset   Esc: Close" :
        motion_demo_ ?
        "L: Locomotion   P: Push\nTap WASD / QE: Step   0: Zero command\nSpace: Passive / Reset   Esc: Close" :
        interactive ?
        "1: Stand   2: Walk after 2 sec   P: Push\nTap WASD / QE: Step   0: Zero command\nSpace: Passive / Reset   Esc: Close" :
        "Automatic replay   Esc: Close";
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, status ? status : state, (help + motion_help_).c_str(), &context_);
    if (interactive) {
        char line[112];
        std::snprintf(line, sizeof(line), "Command   vx %+.2f m/s   vy %+.2f m/s   yaw %+.2f rad/s",
                      command_[0], command_[1], command_[2]);
        mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport, line, nullptr, &context_);
    }
    glfwSwapBuffers(window_);
}
}  // namespace g1
