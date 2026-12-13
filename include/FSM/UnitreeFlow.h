#pragma once

#include "g1/types.h"

namespace g1 {
// The platform performs the request before committing a change of ownership.
enum class Transfer { none, stand, walk, take, give_back, stop };

class UnitreeFlow {
public:
    enum class Platform { robot, simulation };
    explicit UnitreeFlow(Platform platform = Platform::robot) : platform_(platform) {}
    Transfer request(const Input& input, bool controller_ready);
    void confirm(Transfer event);
    Mode mode() const { return mode_; }
    bool user() const { return mode_ == Mode::locomotion; }
    static constexpr unsigned stand_ticks = 2000 / policy_ms;
    static constexpr unsigned neutral_ticks = 500 / policy_ms;
private:
    const Platform platform_;
    Mode mode_ = Mode::passive;
    unsigned age_ = 0, neutral_ = 0;
    bool stand_ = true, walk_ = true, take_ = true, back_ = true;
};

Command measured_hold(const State& state, const JointConfig& joints);
const char* mode_name(Mode mode);
}  // namespace g1
