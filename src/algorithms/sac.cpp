#include "algorithms/sac.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace g1 {
namespace {
template<class T>
bool finite(const T& values) {
    return std::all_of(values.begin(), values.end(), [](float x) { return std::isfinite(x); });
}

std::array<float, 3> torso_down_world(const State& state) {
    const auto [w, x, y, z] = state.quaternion;
    const float norm_sq = w*w + x*x + y*y + z*z;
    if (!std::isfinite(norm_sq) || norm_sq < 0.81f || norm_sq > 1.21f) {
        throw std::runtime_error("invalid torso quaternion");
    }
    const float factor = 2.0f / norm_sq;
    // Training's torso_upvector is MuJoCo framezaxis, expressed in world coordinates.
    return {-factor * (x*z + w*y), -factor * (y*z - w*x), -1.0f + factor * (x*x + y*y)};
}

}

std::array<float, 2> sac_gait_phase(unsigned long long tick) {
    constexpr unsigned units_per_turn = 2000;
    constexpr unsigned units_per_tick = 3 * policy_ms;  // 1.5 turns per second
    constexpr double radians_per_unit = 6.2831853071795864769 / units_per_turn;
    // Use a repeatable 0/pi starting phase each time Velocity is entered.
    const auto left = ((tick % units_per_turn) * units_per_tick) % units_per_turn;
    const auto right = (left + units_per_turn / 2) % units_per_turn;
    return {static_cast<float>(left * radians_per_unit),
            static_cast<float>(right * radians_per_unit)};
}

Observation observe(const State& state, const JointConfig& joints, const Joints& previous,
                    const Twist& velocity, const std::array<float, 2>& phase) {
    Observation obs{};
    const auto down = torso_down_world(state);
    for (std::size_t i = 0; i < 3; ++i) {
        obs[i] = state.gyro[i] * 0.25f;
        obs[3 + i] = down[i];
        obs[93 + i] = velocity[i];
    }
    for (std::size_t i = 0; i < motor_count; ++i) {
        obs[6 + i] = state.q[i] - joints[i].home;
        obs[35 + i] = state.dq[i] * 0.05f;
        obs[64 + i] = previous[i];
    }
    obs[96] = phase[0];
    obs[97] = phase[1];
    if (!finite(obs)) {
        throw std::runtime_error("non-finite policy observation");
    }
    return obs;
}

}
