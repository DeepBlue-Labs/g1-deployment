#pragma once
#include "FSM/FSMState.h"
#include "algorithms/amp_guard.h"
#include "algorithms/tienkung.h"
#include "inference/policy.h"

namespace g1 {
class State_RLBase final : public FSMState {
public:
    State_RLBase(Policy& policy, const JointConfig& joints, PolicyKind kind)
        : policy_(policy), joints_(joints), kind_(kind) {}
    void reset();
    Command targets(const State& state, Twist velocity, float scale);
    Command run(const State& state, const Input& input, unsigned tick, const Command&) override;
    void resume_walking(const Command& last);
    void resume(const Command& last, bool tracking);
private:
    Policy& policy_;
    const JointConfig& joints_;
    PolicyKind kind_;
    AmpGuardControl amp_guard_;
    TienKungControl tienkung_;
    Joints previous_{};
    unsigned long long gait_tick_ = 0;
    Command entry_{};
    enum class Blend { none, gesture, tracking, walking };
    Blend blend_ = Blend::none;
};
}
