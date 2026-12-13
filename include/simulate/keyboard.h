#pragma once

#include "inference/policy.h"
#include <cmath>

namespace g1 {
class KeyboardVelocity {
public:
    explicit KeyboardVelocity(const KeyboardConfig& config) : config_(config) {}

    void reset() { levels_ = {}; }

    // Called only for GLFW_PRESS. Key repeat and release leave the command alone.
    void press(int key) {
        switch (key) {
            case 'W': change(0,  1); break;
            case 'S': change(0, -1); break;
            case 'A': change(1,  1); break;
            case 'D': change(1, -1); break;
            case 'Q': change(2,  1); break;
            case 'E': change(2, -1); break;
            case '0': reset(); break;
        }
    }

    Twist velocity() const {
        return {axis(0), axis(1), axis(2)};
    }

private:
    float limit(std::size_t i, int sign) const {
        return i == 0 && sign < 0 ? config_.backward : config_.positive[i];
    }

    float axis(std::size_t i) const {
        const float value = levels_[i] * config_.step[i];
        const float cap = limit(i, levels_[i]);
        // Avoid an extra level when a multiple of the step rounds just below the cap.
        return std::nextafter(std::abs(value), cap) >= cap ? std::copysign(cap, value) : value;
    }

    void change(std::size_t i, int sign) {
        // Do not accumulate extra presses at the limit. A single reverse press must respond.
        if (sign * axis(i) < limit(i, sign)) levels_[i] += sign;
    }

    KeyboardConfig config_;
    std::array<int, 3> levels_{};
};
}  // namespace g1
