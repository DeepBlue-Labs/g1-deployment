#pragma once
#include "FSM/FSMState.h"

namespace g1 {
struct State_FixStand final : FSMState {
    explicit State_FixStand(const JointConfig& joints) : joints(joints) {}
    static constexpr unsigned duration = 100;
    Joints entry{};
    Command run(const State&, const Input&, unsigned tick, const Command&) override;
private:
    const JointConfig& joints;
};
}
