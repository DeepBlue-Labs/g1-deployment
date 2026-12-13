#include "inference/policy.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>

namespace g1 {
namespace {
template<class T>
bool finite(const T& values) {
    return std::all_of(values.begin(), values.end(), [](float x) { return std::isfinite(x); });
}

std::string extra(std::istream& stream) {
    std::string token;
    stream >> token;
    return token;
}

}

JointConfig load_joints(const std::filesystem::path& path) {
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot open " + path.string());
    }
    JointConfig result{};
    std::set<std::string> names;
    std::string line;
    std::size_t row = 0;
    while (std::getline(file, line)) {
        if (line.empty() || line.front() == '#') {
            continue;
        }
        std::istringstream fields(line);
        std::size_t id;
        Joint joint{};
        if (!(fields >> id >> joint.name >> joint.home >> joint.kp >> joint.kd >>
              joint.lower >> joint.upper >> joint.effort)) {
            throw std::runtime_error("invalid joint configuration row " + std::to_string(row));
        }
        fields >> std::ws;
        if (!fields.eof()) {
            if (!(fields >> joint.armature)) throw std::runtime_error("invalid armature: " + joint.name);
            fields >> std::ws;
        }
        if (!fields.eof()) {
            auto& c = joint.curve;
            if (!(fields >> joint.observation_home >> joint.action_scale >> c.knee_speed >>
                  c.no_load_speed >> c.drive >> c.brake >> c.dry >> c.viscous) ||
                !(joint.action_scale > 0 && c.knee_speed > 0 && c.no_load_speed > c.knee_speed &&
                  c.drive > 0 && c.brake > 0 && c.dry >= 0 && c.viscous >= 0) ||
                !finite(std::array{joint.observation_home, joint.action_scale, c.knee_speed,
                                   c.no_load_speed, c.drive, c.brake, c.dry, c.viscous}))
                throw std::runtime_error("invalid AMP Guard joint profile: " + joint.name);
        }
        if (!extra(fields).empty() ||
            row >= motor_count || id != row || !names.insert(joint.name).second ||
            !finite(std::array{joint.home, joint.kp, joint.kd, joint.lower, joint.upper, joint.effort,
                               joint.armature}) ||
            !(joint.lower < joint.home && joint.home < joint.upper &&
              joint.kp > 0 && joint.kd > 0 && joint.effort > 0 && joint.armature >= 0)) {
            throw std::runtime_error("invalid joint configuration row " + std::to_string(row));
        }
        result[row++] = joint;
    }
    if (row != motor_count) {
        throw std::runtime_error("expected 29 DDS joint rows");
    }
    return result;
}

Twist gravity_in_pelvis(const State& state) {
    const auto [w, x, y, z] = state.quaternion;
    const float norm_sq = w*w + x*x + y*y + z*z;
    if (!(norm_sq >= 0.81f && norm_sq <= 1.21f)) {
        throw std::runtime_error("invalid pelvis quaternion");
    }
    const float factor = 2.0f / norm_sq;
    return {-factor * (x*z - w*y), -factor * (y*z + w*x), -1.0f + factor * (x*x + y*y)};
}

bool upright(const State& state) {
    const auto [w, x, y, z] = state.quaternion;
    const float norm_sq = w*w + x*x + y*y + z*z;
    constexpr float cosine_one_radian = 0.5403023f;
    return norm_sq >= 0.81f && norm_sq <= 1.21f &&
           1.0f - 2.0f * (x*x + y*y) / norm_sq >= cosine_one_radian &&
           finite(state.q) && finite(state.dq) && finite(state.gyro);
}

Twist bounded_twist(Twist value, PolicyKind kind) {
    if (!finite(value)) {
        throw std::runtime_error("non-finite velocity command");
    }
    const auto limits = policy_limits(kind);
    return {std::clamp(value[0], -limits.backward, limits.forward),
            std::clamp(value[1], -limits.lateral, limits.lateral),
            std::clamp(value[2], -limits.yaw, limits.yaw)};
}

}
