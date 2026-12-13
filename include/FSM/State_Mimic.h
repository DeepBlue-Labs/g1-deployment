#pragma once
#include "FSM/State_RLBase.h"
#include "algorithms/gesture.h"

namespace g1 {
struct State_Mimic final : FSMState {
    State_Mimic(const JointConfig& joints, State_RLBase& loco) : joints(joints), loco(loco) {}
    const Gesture* active = nullptr;
    Command entry{};
    void enter(const Gesture& motion, const State& state, const Command& last);
    Command run(const State& state, const Input&, unsigned tick, const Command& last) override;
private:
    const JointConfig& joints;
    State_RLBase& loco;
};
}
