#include "algorithms/amp_guard.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace g1 {
const AmpGuardControl::History& AmpGuardControl::observe(
    const State& state, const JointConfig& joints, const Joints& previous, const Twist& velocity) {
    constexpr std::size_t stride = 9 + 3 * motor_count;
    static_assert(4 * stride == std::tuple_size_v<History>);
    const auto down = gravity_in_pelvis(state);
    std::copy(history_.begin() + stride, history_.end(), history_.begin());
    auto frame = history_.end() - stride;
    std::copy(state.gyro.begin(), state.gyro.end(), frame);
    std::copy(down.begin(), down.end(), frame + 3);
    std::copy(velocity.begin(), velocity.end(), frame + 6);
    for (std::size_t i = 0; i < motor_count; ++i) {
        // The actor observes the stand pose offset even while the arms hold guard.
        frame[9 + i] = state.q[i] - joints[i].observation_home;
        frame[38 + i] = state.dq[i];
        frame[67 + i] = previous[i];
    }
    if (!initialized_) {
        for (auto dest = history_.begin(); dest < frame; dest += stride)
            std::copy_n(frame, stride, dest);
        initialized_ = true;
    }
    return history_;
}

Joints AmpGuardControl::targets(const JointConfig& joints, const Joints& action, float mix) {
    Joints result{};
    for (std::size_t i = 0; i < motor_count; ++i) {
        if (!(joints[i].action_scale > 0) || !std::isfinite(action[i]))
            throw std::runtime_error("invalid AMP Guard scale or action");
        result[i] = joints[i].home + joints[i].action_scale * action[i];
        if (mix < 1) result[i] = joints[i].home + mix * (result[i] - joints[i].home);
    }
    return result;
}
}  // namespace g1
