#pragma once

#include "inference/motion_actor.h"

#include <vector>

namespace g1 {
constexpr int tracking_width = 1012;

// The input and action history follow the reference runtime's robust proprio layout.
class MotionTrack {
public:
    MotionTrack(const std::filesystem::path& directory, const std::filesystem::path& trajectory,
                const JointConfig& joints,
                std::unique_ptr<MotionActor> actor);
    std::size_t frames() const { return reference_.size(); }
    const Joints& kp() const { return kp_; }
    const Joints& kd() const { return kd_; }
    void begin(const State& state);
    Joints target(const State& state, std::size_t frame);
    void check_parity(const std::filesystem::path& path);

private:
    struct Frame {
        Joints q{}, dq{};
        std::array<double, 4> quat{};
    };

    std::array<float, tracking_width> observe(const State& state, std::size_t frame);
    std::array<float, 93> proprioception(const State& state) const;
    Joints home_{}, scale_{}, kp_{}, kd_{}, previous_action_{};
    std::array<std::array<float, 93>, 4> history_{};
    std::array<double, 4> alignment_{};
    std::vector<Frame> reference_;
    std::unique_ptr<MotionActor> actor_;
};
}  // namespace g1
