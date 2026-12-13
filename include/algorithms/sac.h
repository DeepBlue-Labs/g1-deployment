#pragma once
#include "g1/types.h"

namespace g1 {
std::array<float, 2> sac_gait_phase(unsigned long long tick);
Observation observe(const State& state, const JointConfig& joints, const Joints& previous,
                    const Twist& velocity, const std::array<float, 2>& phase = {});
}
