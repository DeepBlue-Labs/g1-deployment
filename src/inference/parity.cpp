#include "inference/policy.h"
#include "algorithms/amp_guard.h"
#include "algorithms/tienkung.h"
#include "algorithms/sac.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>

namespace g1 {
namespace {
std::string extra(std::istream& stream) {
    std::string token;
    stream >> token;
    return token;
}

template<class T>
void read_array(std::istream& stream, T& values) {
    for (auto& value : values) {
        if (!(stream >> value) || !std::isfinite(value)) {
            throw std::runtime_error("invalid numeric parity fixture");
        }
    }
}

template<class T>
void compare(const float* values, const T& expected, float& error) {
    for (std::size_t i = 0; i < expected.size(); ++i) {
        if (!std::isfinite(values[i])) {
            throw std::runtime_error("non-finite parity result");
        }
        error = std::max(error, std::abs(values[i] - expected[i]));
    }
}
}  // namespace

void check_policy(Policy& policy, std::string_view backend, const JointConfig& joints,
                  const std::filesystem::path& fixture, PolicyKind kind) {
    std::ifstream file(fixture);
    if (!file) {
        throw std::runtime_error("cannot open " + fixture.string());
    }
    unsigned count = 0;
    float obs_error = 0, action_error = 0, filtered_error = 0;
    AmpGuardControl amp;
    TienKungControl motion;
    std::string line;
    while (std::getline(file, line)) {
        if (line.empty() || line.front() == '#') {
            continue;
        }
        std::istringstream fields(line);
        State state;
        Twist velocity{};
        read_array(fields, state.quaternion);
        read_array(fields, state.gyro);
        read_array(fields, state.q);
        read_array(fields, state.dq);
        if (kind == PolicyKind::amp_guard) {
            AmpGuardControl::History expected_obs{};
            Joints previous{}, expected_action{}, expected_target{};
            read_array(fields, velocity);
            read_array(fields, previous);
            read_array(fields, expected_obs);
            read_array(fields, expected_action);
            read_array(fields, expected_target);
            const auto& obs = amp.observe(state, joints, previous, velocity);
            const auto action = policy.infer(obs.data());
            const auto target = AmpGuardControl::targets(joints, action);
            compare(obs.data(), expected_obs, obs_error);
            compare(action.data(), expected_action, action_error);
            compare(target.data(), expected_target, filtered_error);
        } else if (uses_tienkung_control(kind)) {
            std::array<float, max_obs_count> expected_obs{};
            std::array<float, 12> expected_action{};
            Joints expected_filtered{};
            read_array(fields, velocity);
            read_array(fields, expected_obs);
            read_array(fields, expected_action);
            read_array(fields, expected_filtered);
            const auto& obs = motion.observe(state, joints, velocity);
            const auto action = policy.infer(obs.data());
            const auto filtered = motion.filter(state, joints, action);
            compare(obs.data(), expected_obs, obs_error);
            compare(action.data(), expected_action, action_error);
            compare(filtered.data(), expected_filtered, filtered_error);
        } else {
            Joints previous{}, expected_action{};
            Observation expected_obs{};
            read_array(fields, previous);
            read_array(fields, velocity);
            std::array<float, 2> phase{};
            if (kind == PolicyKind::sac_phase) {
                long long tick;
                if (!(fields >> tick) || tick < 0) {
                    throw std::runtime_error("invalid gait tick in parity fixture");
                }
                phase = sac_gait_phase(static_cast<unsigned long long>(tick));
            }
            read_array(fields, expected_obs);
            read_array(fields, expected_action);
            const auto obs = observe(state, joints, previous, velocity, phase);
            const auto action = policy.infer(obs.data());
            compare(obs.data(), expected_obs, obs_error);
            compare(action.data(), expected_action, action_error);
        }
        if (!extra(fields).empty()) {
            throw std::runtime_error("extra columns in parity fixture");
        }
        ++count;
    }
    std::cout << backend << " parity " << count << " cases, max obs error " << obs_error
              << ", max action error " << action_error;
    if (uses_tienkung_control(kind)) {
        std::cout << ", max filtered action error " << filtered_error;
    }
    if (kind == PolicyKind::amp_guard) std::cout << ", max target error " << filtered_error;
    std::cout << '\n';
    // TienKung history contains previous inferred actions, so GPU error can feed back into observations.
    const float obs_tolerance = uses_tienkung_control(kind) ? 2e-4f : 2e-6f;
    if (count != 12 || obs_error > obs_tolerance || action_error > 2e-4f || filtered_error > 2e-4f) {
        throw std::runtime_error("policy parity check failed");
    }
}
}  // namespace g1
