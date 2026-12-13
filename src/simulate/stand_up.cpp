#include "simulate/stand_up.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace g1 {
void StandUp::reset() {
    amp_ = {};
    previous_ = {};
    guard_ = 0;
    stable_ticks_ = 0;
}

Command StandUp::run(const State& state, double height) {
    // G1AmpGuardFlat GuardFall: release the arms near the floor and restore
    // guard over 0.4 s as pelvis height and orientation recover.
    const float up = -gravity_in_pelvis(state)[2];
    if (!std::isfinite(height)) throw std::runtime_error("invalid recovery height");
    constexpr double cos70 = 0.3420201433, cos30 = 0.8660254038;
    const double support = std::min((height - 0.5) / 0.20, (up - cos70) / (cos30 - cos70));
    guard_ = std::clamp(support, 0.0, double(guard_ + policy_ms / 400.0f));
    guard_ = std::min(guard_, 1.0f);
    stable_ticks_ = height >= 0.70 && up >= cos30 && upright(state) ? stable_ticks_ + 1 : 0;

    const auto& obs = amp_.observe(state, joints_, previous_, {});
    previous_ = actor_.infer(obs.data());
    Command cmd;
    cmd.mode = Mode::unitree_stand;
    cmd.q = AmpGuardControl::targets(joints_, previous_);
    for (std::size_t i = 0; i < motor_count; ++i) {
        const auto& joint = joints_[i];
        if (i >= 15) {
            // Unconstrained arms use the ordinary AMP stand offsets and scales.
            const float scale = (i - 15) % 7 >= 5 ? 0.29032523f : 0.43857731f;
            const float free_arm = joint.observation_home + previous_[i] * scale;
            cmd.q[i] = free_arm + guard_ * (cmd.q[i] - free_arm);
        }
        cmd.q[i] = std::clamp(cmd.q[i], joint.lower, joint.upper);
        cmd.kp[i] = joint.kp;
        cmd.kd[i] = joint.kd;
    }
    return cmd;
}
}  // namespace g1
