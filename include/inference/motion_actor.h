#pragma once

#include "inference/policy.h"

namespace g1 {
class MotionActor {
public:
    virtual ~MotionActor() = default;
    virtual Joints infer(const float* obs, std::size_t frame) = 0;
};
std::unique_ptr<MotionActor> open_motion_actor(const std::filesystem::path& model);
}
