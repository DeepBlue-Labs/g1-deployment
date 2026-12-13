#pragma once
#include "algorithms/gesture.h"

namespace g1 {
void simulate_unitree(const std::filesystem::path& root, const Deployment& config,
                      Policy& policy, const JointConfig& joints, const LoadedMotions& motions,
                      bool interactive, bool cycle, float seconds, Twist velocity);
}
