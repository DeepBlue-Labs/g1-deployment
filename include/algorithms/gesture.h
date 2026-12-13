#pragma once

#include "algorithms/motion_track.h"

#include "g1/deploy.h"
#include <vector>

namespace g1 {
using ShoulderOffsets = std::array<float, 2>;

constexpr float gesture_range = 0.25f;
constexpr float gesture_step = 0.4f * policy_ms / 1000.0f;
constexpr std::array<std::size_t, 2> gesture_shoulders{15, 22};

struct Gesture {
    std::vector<ShoulderOffsets> frames;
    std::unique_ptr<Policy> correction;
    std::unique_ptr<MotionTrack> tracking;
    std::size_t frame_count() const {
        return tracking ? tracking->frames() : frames.size();
    }
};

struct LoadedMotions {
    std::vector<std::unique_ptr<Gesture>> storage;
    std::vector<const Gesture*> slots() const;
};
LoadedMotions load_motions(const Deployment& config, const JointConfig& joints);
}  // namespace g1
