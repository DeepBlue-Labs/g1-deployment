#include "FSM/State_RLBase.h"
#include "FSM/FSMState.h"
#include "algorithms/sac.h"
#include <cmath>
#include <stdexcept>

namespace g1 {
void State_RLBase::reset() {
    previous_.fill(0);
    amp_guard_ = {};
    tienkung_ = {};
    gait_tick_ = 0;
    blend_ = Blend::none;
}

void State_RLBase::resume(const Command& last, bool tracking) {
    if (tracking) reset();
    entry_ = last;
    blend_ = tracking ? Blend::tracking : Blend::gesture;
}

void State_RLBase::resume_walking(const Command& last) {
    reset();
    entry_ = last;
    blend_ = Blend::walking;
    // Express the last applied target in the incoming actor's action coordinates.
    if (uses_tienkung_control(kind_)) return;
    for (std::size_t i = 0; i < motor_count; ++i) {
        const float scale = kind_ == PolicyKind::amp_guard ? joints_[i].action_scale : 1.0f;
        previous_[i] = (last.q[i] - joints_[i].home) / scale;
    }
}

Command State_RLBase::targets(const State& state, Twist velocity, float scale) {
    Command cmd;
    if (kind_ == PolicyKind::amp_guard) {
        const auto& obs = amp_guard_.observe(state, joints_, previous_, velocity);
        previous_ = policy_.infer(obs.data());
        cmd.q = AmpGuardControl::targets(joints_, previous_, scale);
    } else if (uses_tienkung_control(kind_)) {
        const auto& obs = tienkung_.observe(state, joints_, velocity);
        previous_ = tienkung_.filter(state, joints_, policy_.infer(obs.data()));
        scale = tienkung_action_scale;
    } else {
        const auto phase = kind_ == PolicyKind::sac_phase ? sac_gait_phase(gait_tick_++) : std::array<float, 2>{};
        const auto obs = observe(state, joints_, previous_, velocity, phase);
        previous_ = policy_.infer(obs.data());
    }
    cmd.mode = Mode::locomotion;
    for (std::size_t i = 0; i < motor_count; ++i) {
        if (!std::isfinite(previous_[i])) throw std::runtime_error("non-finite policy action");
        if (kind_ != PolicyKind::amp_guard) cmd.q[i] = joints_[i].home + scale * previous_[i];
        cmd.kp[i] = joints_[i].kp;
        cmd.kd[i] = joints_[i].kd;
    }
    return cmd;
}

Command State_RLBase::run(const State& state, const Input& input, unsigned tick, const Command&) {
    const bool blending = blend_ != Blend::none;
    const unsigned duration = blend_ == Blend::walking ? 4 : blend_ == Blend::tracking ? 25 : 20;
    const float mix = transition_mix(tick, duration);
    auto velocity = bounded_twist(input.velocity, kind_);
    if (blend_ == Blend::tracking) {
        for (auto& axis : velocity) axis *= mix;
    }
    Command cmd = targets(state, velocity, blending ? 1.0f : mix);
    for (std::size_t i = 0; i < motor_count; ++i) {
        if (blending) {
            cmd.q[i] = entry_.q[i] + mix * (cmd.q[i] - entry_.q[i]);
            if (blend_ == Blend::tracking || blend_ == Blend::walking) {
                cmd.kp[i] = entry_.kp[i] + mix * (cmd.kp[i] - entry_.kp[i]);
                cmd.kd[i] = entry_.kd[i] + mix * (cmd.kd[i] - entry_.kd[i]);
            }
        }
        cmd.q[i] = std::clamp(cmd.q[i], joints_[i].lower, joints_[i].upper);
    }
    if (tick >= duration) blend_ = Blend::none;
    return cmd;
}
}
