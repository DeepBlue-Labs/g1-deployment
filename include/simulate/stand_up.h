#pragma once
#include "algorithms/amp_guard.h"
#include "inference/policy.h"

namespace g1 {
// Simulation-only recovery. The real robot's official service owns stand-up.
class StandUp {
public:
    StandUp(Policy& actor, const JointConfig& joints) : actor_(actor), joints_(joints) {}
    void reset();
    Command run(const State&, double height);
    bool ready() const { return stable_ticks_ >= 300 / policy_ms; }
private:
    Policy& actor_;
    const JointConfig& joints_;
    AmpGuardControl amp_;
    Joints previous_{};
    float guard_ = 0;
    unsigned stable_ticks_ = 0;
};
}
