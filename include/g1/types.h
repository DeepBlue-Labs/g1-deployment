#pragma once

#include <array>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>

namespace g1 {
constexpr std::size_t motor_count = 29;
constexpr std::size_t obs_count = 98;
constexpr std::size_t tienkung_frame_count = 102;
constexpr std::size_t tienkung_history_count = 10;
constexpr std::size_t max_obs_count = tienkung_frame_count * tienkung_history_count;
constexpr float tienkung_action_scale = 0.25f;
constexpr int policy_ms = 20;
constexpr int motor_ms = 2;
constexpr int mode_machine = 5;
using Joints = std::array<float, motor_count>;
using Observation = std::array<float, obs_count>;
using Twist = std::array<float, 3>;

enum class PolicyKind { amp_guard, sac, sac_phase, tienkung_v9 };
constexpr bool uses_tienkung_control(PolicyKind kind) {
    return kind == PolicyKind::tienkung_v9;
}
constexpr bool uses_pelvis_imu(PolicyKind kind) {
    return kind == PolicyKind::amp_guard || uses_tienkung_control(kind);
}
struct VelocityLimits {
    float forward, backward, lateral, yaw;
};

// Keep physical sticks on the original scale regardless of the simulated policy.
inline constexpr VelocityLimits joystick_limits{1.0f, 0.5f, 0.2f, 0.3f};
constexpr VelocityLimits policy_limits(PolicyKind kind) {
    if (kind == PolicyKind::amp_guard) return {1.0f, 0.5f, 0.5f, 1.0f};
    if (uses_tienkung_control(kind)) return {0.5f, 0.1f, 0.1f, 0.25f};
    return joystick_limits;
}

struct TensorShape {
    int input, output;
};
constexpr TensorShape tensor_shape(PolicyKind kind) {
    if (kind == PolicyKind::amp_guard) return {384, 29};
    return uses_tienkung_control(kind) ? TensorShape{1020, 12} : TensorShape{98, 29};
}

struct MotorCurve {
    float knee_speed, no_load_speed, drive, brake, dry, viscous;
};

struct Joint {
    std::string name;
    float home, kp, kd, lower, upper, effort;
    float armature = 0;
    float observation_home = 0, action_scale = 0;
    MotorCurve curve{};
};
using JointConfig = std::array<Joint, motor_count>;

struct State {
    Joints q{}, dq{};
    std::array<float, 4> quaternion{};
    std::array<float, 3> gyro{};
    std::array<float, 4> pelvis_quaternion{};
    std::array<float, 3> pelvis_gyro{};
};

struct Input {
    bool stand = false;
    bool walk = false;
    bool stop = false;
    Twist velocity{};
    int motion_slot = -1;
    bool takeover = false, give_back = false;
};

enum class Mode { passive, fix_stand, locomotion, motion_demo, unitree_stand, unitree_velocity };
struct Command {
    Joints q{}, kp{}, kd{};
    Mode mode = Mode::passive;
};

Twist gravity_in_pelvis(const State& state);
bool upright(const State& state);
Twist bounded_twist(Twist value, PolicyKind kind);
}  // namespace g1
