#pragma once
#include "algorithms/gesture.h"

namespace g1 {
int probe_robot(const std::string& interface, PolicyKind kind);
void run_dds(const std::string& interface, bool simulation, const Deployment& config,
             Policy& policy, const JointConfig& joints, const LoadedMotions& motions, bool unitree);
}
