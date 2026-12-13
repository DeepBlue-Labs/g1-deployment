#pragma once
#include "algorithms/gesture.h"
#include <functional>

namespace g1 {
using ReadRobot = std::function<bool(State&, Input&)>;
void run_unitree_loco(const Deployment&, Policy&, const JointConfig&, const LoadedMotions&,
                      const ReadRobot&);
}
