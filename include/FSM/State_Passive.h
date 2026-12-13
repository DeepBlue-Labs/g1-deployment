#pragma once
#include "FSM/FSMState.h"

namespace g1 {
struct State_Passive final : FSMState {
    Command run(const State&, const Input&, unsigned, const Command&) override;
};
Command damping();
}
