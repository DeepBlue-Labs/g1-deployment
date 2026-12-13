#include "FSM/State_Passive.h"

namespace g1 {
Command State_Passive::run(const State&, const Input&, unsigned, const Command&) {
    return damping();
}

Command damping() {
    Command cmd;
    cmd.kd.fill(3.0f);
    return cmd;
}
}
