#pragma once
#include "FSM/State_FixStand.h"
#include "FSM/State_Mimic.h"
#include "FSM/State_Passive.h"

namespace g1 {
class CtrlFSM {
public:
    CtrlFSM(Policy& policy, const JointConfig& joints, PolicyKind kind,
            std::vector<const Gesture*> motions = {})
        : motions_(std::move(motions)), loco_(policy, joints, kind), stand_(joints), mimic_(joints, loco_) {}
    CtrlFSM(const CtrlFSM&) = delete;
    CtrlFSM& operator=(const CtrlFSM&) = delete;
    Command step(const State& state, const Input& input);
    void take_control(const Command& entry, bool moving = false);
    bool can_start_demo() const { return current_ == &loco_; }
private:
    std::vector<const Gesture*> motions_;
    State_RLBase loco_;
    State_FixStand stand_;
    State_Mimic mimic_;
    State_Passive passive_;
    FSMState* current_ = &passive_;
    unsigned tick_ = 0;
    bool wait_for_center_ = false;
    bool previous_stand_ = true, previous_walk_ = true, previous_demo_ = true;
    Command last_{};
};
}
