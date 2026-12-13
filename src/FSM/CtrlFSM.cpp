#include "FSM/CtrlFSM.h"
#include <limits>

namespace g1 {
void CtrlFSM::take_control(const Command& entry, bool moving) {
    current_ = &loco_;
    last_ = entry;
    if (moving) loco_.resume_walking(entry);
    else loco_.resume(entry, true);
    wait_for_center_ = false;
    tick_ = 0;
    previous_stand_ = previous_walk_ = previous_demo_ = true;
}

Command CtrlFSM::step(const State& state, const Input& input) {
    const bool stand_edge = input.stand && !previous_stand_;
    const bool walk_edge = input.walk && !previous_walk_;
    const bool play = input.motion_slot >= 0 && !previous_demo_;
    previous_stand_ = input.stand;
    previous_walk_ = input.walk;
    previous_demo_ = input.motion_slot >= 0;

    if (input.stop || !upright(state)) {
        current_ = &passive_;
        wait_for_center_ = false;
    } else if (current_ == &passive_ && stand_edge) {
        current_ = &stand_;
        stand_.entry = state.q;
        tick_ = 0;
    } else if (current_ == &stand_ && tick_ >= State_FixStand::duration && walk_edge) {
        current_ = &loco_;
        loco_.reset();
        tick_ = 0;
    } else if (current_ == &mimic_ && tick_ >= mimic_.active->frame_count()) {
        current_ = &loco_;
        loco_.resume(last_, bool(mimic_.active->tracking));
        tick_ = 0;
    } else if (current_ == &loco_ && play) {
        mimic_.enter(*motions_.at(input.motion_slot), state, last_);
        current_ = &mimic_;
        wait_for_center_ = true;
        tick_ = 0;
    }
    Input effective = input;
    if (wait_for_center_) {
        if (current_ == &loco_ && input.velocity == Twist{}) wait_for_center_ = false;
        effective.velocity = {};
    }
    last_ = current_->run(state, effective, tick_, last_);
    if (tick_ < std::numeric_limits<unsigned>::max()) ++tick_;
    return last_;
}
}
