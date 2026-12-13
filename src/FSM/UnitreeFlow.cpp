#include "FSM/UnitreeFlow.h"

#include <algorithm>
#include <stdexcept>

namespace g1 {
const char* mode_name(Mode mode) {
    switch (mode) {
        case Mode::unitree_stand: return "UnitreeStand";
        case Mode::unitree_velocity: return "UnitreeVelocity";
        case Mode::locomotion: return "Locomotion";
        case Mode::motion_demo: return "MotionTrack";
        case Mode::fix_stand: return "FixStand";
        default: return "Passive";
    }
}

Transfer UnitreeFlow::request(const Input& input, bool controller_ready) {
    const bool stand = input.stand && !stand_, walk = input.walk && !walk_;
    const bool take = input.takeover && !take_, back = input.give_back && !back_;
    stand_ = input.stand;
    walk_ = input.walk;
    take_ = input.takeover;
    back_ = input.give_back;
    if (input.stop) return mode_ == Mode::passive ? Transfer::none : Transfer::stop;

    age_ = std::min(stand_ticks, age_ + 1);
    const bool idle = input.velocity == Twist{} && input.motion_slot < 0 && (!user() || controller_ready);
    neutral_ = idle ? std::min(neutral_ticks, neutral_ + 1) : 0;
    if (mode_ == Mode::passive && stand) return Transfer::stand;
    if (mode_ == Mode::unitree_stand && walk && age_ >= stand_ticks && idle) return Transfer::walk;
    const bool can_switch = platform_ == Platform::simulation
        ? input.motion_slot < 0 && controller_ready
        : neutral_ == neutral_ticks;
    if (can_switch && input.takeover != input.give_back) {
        if (mode_ == Mode::unitree_velocity && take) return Transfer::take;
        if (user() && back) return Transfer::give_back;
    }
    return Transfer::none;
}

void UnitreeFlow::confirm(Transfer event) {
    switch (event) {
        case Transfer::stand: mode_ = Mode::unitree_stand; break;
        case Transfer::walk:
        case Transfer::give_back: mode_ = Mode::unitree_velocity; break;
        case Transfer::take: mode_ = Mode::locomotion; break;
        case Transfer::stop: mode_ = Mode::passive; break;
        case Transfer::none: return;
    }
    age_ = neutral_ = 0;
}

Command measured_hold(const State& state, const JointConfig& joints) {
    if (!upright(state)) throw std::runtime_error("invalid posture at handoff");
    Command cmd;
    cmd.mode = Mode::locomotion;
    for (std::size_t i = 0; i < motor_count; ++i) {
        cmd.q[i] = std::clamp(state.q[i], joints[i].lower, joints[i].upper);
        cmd.kp[i] = joints[i].kp;
        cmd.kd[i] = joints[i].kd;
    }
    return cmd;
}
}  // namespace g1
