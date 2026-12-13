#include "FSM/State_FixStand.h"
#include "FSM/FSMState.h"

namespace g1 {
Command State_FixStand::run(const State&, const Input&, unsigned tick, const Command&) {
    Command cmd;
    cmd.mode = Mode::fix_stand;
    const float mix = transition_mix(tick, duration);
    for (std::size_t i = 0; i < motor_count; ++i) {
        const auto& j = joints[i];
        cmd.q[i] = std::clamp(entry[i] + mix * (j.home - entry[i]), j.lower, j.upper);
        cmd.kp[i] = j.kp * mix;
        cmd.kd[i] = 3.0f + mix * (j.kd - 3.0f);
    }
    return cmd;
}
}
