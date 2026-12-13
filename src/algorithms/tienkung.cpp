#include "algorithms/tienkung.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace g1 {
namespace {
// TienKung-Lab control layout (v9), expressed in Unitree G1 motor IDs.
constexpr std::array<int, motor_count> observation_order{
    0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10,
    16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28,
};
constexpr std::array<int, 12> action_order{1, 0, 2, 3, 4, 5, 7, 6, 8, 9, 10, 11};
constexpr double two_pi = 6.2831853071795864769;
constexpr double gait_cycle = 0.85;
constexpr float target_margin = 0.015f;
constexpr float filter_alpha = 0.35f;

Twist bounded_command(const Twist& velocity) {
    constexpr Twist deadband{0.03f, 0.03f, 0.06f};
    auto command = bounded_twist(velocity, PolicyKind::tienkung_v9);
    for (std::size_t i = 0; i < command.size(); ++i) {
        if (std::abs(command[i]) < deadband[i]) command[i] = 0;
    }
    return command;
}

}  // namespace

const std::array<float, max_obs_count>& TienKungControl::observe(
    const State& state, const JointConfig& joints, const Twist& velocity) {
    std::array<float, tienkung_frame_count> frame{};
    const auto down = gravity_in_pelvis(state);
    std::copy(state.gyro.begin(), state.gyro.end(), frame.begin());
    std::copy(down.begin(), down.end(), frame.begin() + 3);
    const auto command = bounded_command(velocity);
    std::copy(command.begin(), command.end(), frame.begin() + 6);
    for (std::size_t i = 0; i < motor_count; ++i) {
        const int motor = observation_order[i];
        frame[9 + i] = state.q[motor] - joints[motor].home;
        frame[38 + i] = state.dq[motor];
        frame[67 + i] = previous_[motor];
    }
    const double phase = static_cast<double>(tick_) * (policy_ms / 1000.0) / gait_cycle;
    if (command != Twist{}) {
        // Match the scripted controller's FP32 phase wrapping and trigonometry.
        constexpr std::array<float, 2> offsets{0.38f, 0.88f};
        for (std::size_t i = 0; i < offsets.size(); ++i) {
            const float phase_with_offset = static_cast<float>(phase) + offsets[i];
            const float radians = static_cast<float>(two_pi) * (phase_with_offset - std::floor(phase_with_offset));
            frame[96 + i] = std::sin(radians);
            frame[98 + i] = std::cos(radians);
        }
        frame[100] = frame[101] = 0.38f;
    }
    for (auto& entry : frame) {
        if (!std::isfinite(entry)) {
            throw std::runtime_error("non-finite TienKung observation");
        }
        entry = std::clamp(entry, -100.0f, 100.0f);
    }
    if (tick_ == 0) {
        for (std::size_t i = 0; i < tienkung_history_count; ++i) {
            std::copy(frame.begin(), frame.end(), history_.begin() + i * tienkung_frame_count);
        }
    } else {
        std::move(history_.begin() + tienkung_frame_count, history_.end(), history_.begin());
        std::copy(frame.begin(), frame.end(), history_.end() - tienkung_frame_count);
    }
    return history_;
}

Joints TienKungControl::filter(const State& state, const JointConfig& joints, const Joints& raw) {
    const auto down = gravity_in_pelvis(state);
    const float pitch = std::clamp(3.5f * down[0] + 0.38f * state.gyro[1], -0.25f, 0.25f);
    const float roll = std::clamp(-3.5f * down[1] + 0.38f * state.gyro[0], -0.2f, 0.2f);
    for (std::size_t i = 0; i < action_order.size(); ++i) {
        const int id = action_order[i];
        const auto& joint = joints[id];
        float action = raw[i];
        if (!std::isfinite(action)) {
            throw std::runtime_error("non-finite TienKung action");
        }
        if (id == 4 || id == 10) action += pitch / tienkung_action_scale;
        if (id == 5 || id == 11) action += roll / tienkung_action_scale;
        const float lower = std::max(-4.0f, (joint.lower + target_margin - joint.home) / tienkung_action_scale);
        const float upper = std::min(4.0f, (joint.upper - target_margin - joint.home) / tienkung_action_scale);
        if (lower > 0.0f || upper < 0.0f) {
            throw std::runtime_error("TienKung home pose outside target range: " + joint.name);
        }
        previous_[id] = filter_alpha * std::clamp(action, lower, upper) +
                        (1.0f - filter_alpha) * previous_[id];
    }
    ++tick_;
    return previous_;
}
}  // namespace g1
