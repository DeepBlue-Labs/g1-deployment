#pragma once
#include "g1/types.h"

namespace g1 {
class TienKungControl {
public:
    const std::array<float, max_obs_count>& observe(const State& state, const JointConfig& joints,
                                                    const Twist& velocity);
    Joints filter(const State& state, const JointConfig& joints, const Joints& raw);

private:
    std::array<float, max_obs_count> history_{};
    Joints previous_{};
    unsigned long long tick_ = 0;
};

}
