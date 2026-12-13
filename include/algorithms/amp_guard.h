#pragma once
#include "g1/types.h"

namespace g1 {
class AmpGuardControl {
public:
    using History = std::array<float, tensor_shape(PolicyKind::amp_guard).input>;
    const History& observe(const State&, const JointConfig&, const Joints& previous, const Twist&);
    static Joints targets(const JointConfig&, const Joints& action, float mix = 1.0f);

private:
    History history_{};
    bool initialized_ = false;
};
}  // namespace g1
