#pragma once
#include "g1/types.h"

namespace g1 {
class Policy {
public:
    virtual ~Policy() = default;
    virtual Joints infer(const float* input) = 0;
};

struct KeyboardConfig {
    Twist positive{0.35f, 0.18f, 0.25f};
    float backward = 0.35f;
    Twist step{0.05f, 0.03f, 0.05f};
};

struct PolicyFiles {
    std::filesystem::path model, fixture;
    PolicyKind kind;
    std::filesystem::path joints, scene;
    KeyboardConfig keyboard{};
};

std::unique_ptr<Policy> open_policy(const std::filesystem::path& path, TensorShape shape);
std::string_view backend_name();
JointConfig load_joints(const std::filesystem::path& path);
void check_policy(Policy& policy, std::string_view backend, const JointConfig& joints,
                  const std::filesystem::path& fixture, PolicyKind kind);

}  // namespace g1
