#pragma once
#include "inference/policy.h"
#include <cstdint>
#include <map>
#include <vector>

namespace g1 {
struct LaunchOptions {
    std::string config, policy;
    std::map<std::string, std::string> motions;
};
LaunchOptions parse_launch_options(int& argc, char** argv);

namespace buttons {
constexpr uint16_t r2 = 1u << 4, l2 = 1u << 5, a = 1u << 8, b = 1u << 9;
constexpr uint16_t x = 1u << 10, y = 1u << 11, up = 1u << 12,
                   right = 1u << 13, left = 1u << 15;
}
struct MotionSlot {
    std::string name, gamepad;
    char keyboard;
    uint16_t mask;
    std::filesystem::path model, reference, parameters;
    bool tracking() const { return parameters.empty(); }
};
struct Deployment {
    PolicyFiles loco;
    std::vector<MotionSlot> motions;
    int gamepad_slot(uint16_t pressed) const;
    bool uses_tracking() const;
};
struct UnitreeSimulationPolicies {
    PolicyFiles recovery, walk;
};
UnitreeSimulationPolicies load_unitree_proxy(const std::filesystem::path& root);
Deployment load_deployment(const std::filesystem::path& root, const LaunchOptions& options,
                           bool simulation);
}
