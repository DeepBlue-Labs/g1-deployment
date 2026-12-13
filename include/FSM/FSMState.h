#pragma once
#include "g1/types.h"
#include <algorithm>

namespace g1 {
class FSMState {
public:
    virtual ~FSMState() = default;
    virtual Command run(const State& state, const Input& input, unsigned tick, const Command& last) = 0;
};

inline float transition_mix(unsigned tick, unsigned duration) {
    const float t = static_cast<float>(std::min(tick, duration)) / duration;
    return t * t * (3.0f - 2.0f * t);
}
}
