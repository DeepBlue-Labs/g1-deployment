#include "algorithms/motion_track.h"
#include <cnpy.h>
#include <picojson.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <numeric>
#include <sstream>
#include <stdexcept>

namespace g1 {
namespace {
using Quaternion = std::array<double, 4>;
constexpr std::size_t history_count = 4;
constexpr std::size_t horizon_count = 10;
constexpr std::size_t horizon_stride = 5;

template<class Values>
void read_values(std::istream& stream, Values& values) {
    for (auto& value : values) {
        if (!(stream >> value) || !std::isfinite(value)) {
            throw std::runtime_error("invalid tracking data");
        }
    }
}

double motion_number(const cnpy::NpyArray& array, std::size_t index) {
    if (array.kind == 'f' && array.word_size == sizeof(float)) return array.data<float>()[index];
    if (array.kind == 'f' && array.word_size == sizeof(double)) return array.data<double>()[index];
    throw std::runtime_error("expected a floating-point motion array");
}

template<class Row>
void read_motion_row(const cnpy::NpyArray& array, std::size_t frame, Row& row) {
    for (std::size_t j = 0; j < row.size(); ++j) {
        const auto index = array.fortran_order ? j * array.shape[0] + frame : frame * row.size() + j;
        row[j] = motion_number(array, index);
        if (!std::isfinite(row[j])) throw std::runtime_error("non-finite motion reference");
    }
}

template<class Value>
Quaternion normalized(const std::array<Value, 4>& value) {
    const Quaternion q{value[0], value[1], value[2], value[3]};
    const double norm = std::sqrt(std::inner_product(q.begin(), q.end(), q.begin(), 0.0));
    if (!(norm >= 0.9 && norm <= 1.1)) {
        throw std::runtime_error("invalid tracking pelvis quaternion");
    }
    return {q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm};
}

Quaternion product(const Quaternion& a, const Quaternion& b) {
    const auto [w, x, y, z] = a;
    return {
        w*b[0] - x*b[1] - y*b[2] - z*b[3],
        w*b[1] + x*b[0] + y*b[3] - z*b[2],
        w*b[2] - x*b[3] + y*b[0] + z*b[1],
        w*b[3] + x*b[2] - y*b[1] + z*b[0],
    };
}

double yaw(const Quaternion& q) {
    const auto [w, x, y, z] = q;
    return std::atan2(2*(x*y + w*z), 1 - 2*(y*y + z*z));
}

template<class Values>
float error(const Values& actual, const Values& expected) {
    float worst = 0;
    for (std::size_t i = 0; i < actual.size(); ++i) {
        if (!std::isfinite(actual[i])) {
            throw std::runtime_error("non-finite tracking inference");
        }
        worst = std::max(worst, std::abs(actual[i] - expected[i]));
    }
    return worst;
}
}  // namespace

MotionTrack::MotionTrack(const std::filesystem::path& directory, const std::filesystem::path& trajectory,
                         const JointConfig& joints,
                         std::unique_ptr<MotionActor> actor)
    : actor_(std::move(actor)) {
    std::ifstream file(directory / "contract.json");
    picojson::value contract;
    if (!file || !picojson::parse(contract, file).empty() || !contract.is<picojson::object>()) {
        throw std::runtime_error("invalid motion contract in " + directory.string());
    }
    const auto& fields = contract.get<picojson::object>();
    const auto expect = [&](const char* key, const picojson::value& expected) {
        if (fields.at(key) != expected) throw std::runtime_error(std::string("unsupported motion contract: ") + key);
    };
    expect("policy_kind", picojson::value(std::string("robust_proprio")));
    expect("reset_action_history", picojson::value(std::string("measured_pose_hold")));
    expect("observation_history", picojson::value(4.0));
    expect("observation_width", picojson::value(double(tracking_width)));
    expect("control_dt", picojson::value(0.02));
    const auto array = [&](const char* key) -> const picojson::array& {
        const auto& v = fields.at(key);
        if (!v.is<picojson::array>() || v.get<picojson::array>().size() != motor_count) {
            throw std::runtime_error(std::string("invalid motion joint array: ") + key);
        }
        return v.get<picojson::array>();
    };
    const auto& names = array("joint_names");
    for (std::size_t i = 0; i < motor_count; ++i) {
        if (!names[i].is<std::string>() || names[i].get<std::string>() != joints[i].name) {
            throw std::runtime_error("unexpected motion contract joint order");
        }
    }
    const auto read = [&](const char* key, Joints& values) {
        const auto& items = array(key);
        for (std::size_t i = 0; i < values.size(); ++i) {
            if (!items[i].is<double>()) throw std::runtime_error(std::string("invalid joint parameter: ") + key);
            values[i] = items[i].get<double>();
        }
    };
    read("default_joint_pos", home_);
    read("action_scale", scale_);
    read("kp", kp_);
    read("kd", kd_);
    for (std::size_t i = 0; i < motor_count; ++i) {
        if (!(home_[i] >= joints[i].lower && home_[i] <= joints[i].upper &&
              scale_[i] > 0 && scale_[i] <= 1 && kp_[i] > 0 && kp_[i] <= 200 &&
              kd_[i] >= 0 && kd_[i] <= 10)) throw std::runtime_error("invalid motion joint parameters");
    }
    const auto arrays = cnpy::npz_load(trajectory.string());
    const auto& fps = arrays.at("fps");
    if (fps.num_vals != 1 || motion_number(fps, 0) != 50) {
        throw std::runtime_error("expected a 50 Hz motion reference");
    }
    const auto& positions = arrays.at("joint_pos");
    const auto& velocities = arrays.at("joint_vel");
    const auto& orientations = arrays.at("root_quat_w");
    const auto count = positions.shape.at(0);
    if (count < 2 || count > 1500 ||
        positions.shape != std::vector<std::size_t>{count, motor_count} ||
        velocities.shape != positions.shape ||
        orientations.shape != std::vector<std::size_t>{count, 4}) {
        throw std::runtime_error("invalid NPZ motion reference dimensions");
    }
    const auto& reference_names = arrays.at("joint_names");
    if (reference_names.shape != std::vector<std::size_t>{motor_count} || reference_names.kind != 'U') {
        throw std::runtime_error("expected joint_names in motion reference");
    }
    const auto width = reference_names.word_size / 4;
    for (std::size_t j = 0; j < motor_count; ++j) {
        const auto* name = reference_names.data<uint32_t>() + j * width;
        const auto* end = std::find(name, name + width, 0u);
        if (!std::equal(name, end, joints[j].name.begin(), joints[j].name.end())) {
            throw std::runtime_error("unexpected joint order in motion reference");
        }
    }
    reference_.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        auto& frame = reference_[i];
        read_motion_row(positions, i, frame.q);
        read_motion_row(velocities, i, frame.dq);
        read_motion_row(orientations, i, frame.quat);
        frame.quat = normalized(frame.quat);
    }
}

std::array<float, 93> MotionTrack::proprioception(const State& state) const {
    const auto [w, x, y, z] = normalized(state.pelvis_quaternion);
    std::array<float, 93> values{};
    values[0] = static_cast<float>(-2*(x*z - w*y));
    values[1] = static_cast<float>(-2*(y*z + w*x));
    values[2] = static_cast<float>(-1 + 2*(x*x + y*y));
    std::copy(state.pelvis_gyro.begin(), state.pelvis_gyro.end(), values.begin() + 3);
    for (std::size_t i = 0; i < motor_count; ++i) {
        values[6 + i] = state.q[i] - home_[i];
        values[35 + i] = state.dq[i];
        values[64 + i] = previous_action_[i];
    }
    return values;
}

void MotionTrack::begin(const State& state) {
    const double angle = yaw(normalized(state.pelvis_quaternion)) - yaw(reference_.front().quat);
    alignment_ = {std::cos(angle / 2), 0, 0, std::sin(angle / 2)};
    for (std::size_t i = 0; i < motor_count; ++i) {
        previous_action_[i] = (state.q[i] - home_[i]) / scale_[i];
    }
    history_.fill(proprioception(state));
}

std::array<float, tracking_width> MotionTrack::observe(const State& state, std::size_t frame) {
    std::rotate(history_.begin(), history_.begin() + 1, history_.end());
    history_.back() = proprioception(state);
    std::array<float, tracking_width> obs{};
    auto current = obs.begin();
    // Four oldest-to-newest frames of each term, followed by the reference goal.
    constexpr std::array<std::size_t, 6> terms{0, 3, 6, 35, 64, 93};
    static_assert(history_count * terms.back() + horizon_count * (2 * motor_count + 6) == tracking_width);
    for (std::size_t t = 0; t + 1 < terms.size(); ++t) {
        for (const auto& row : history_) {
            current = std::copy(row.begin() + terms[t], row.begin() + terms[t + 1], current);
        }
    }
    for (std::size_t i = 0; i < horizon_count; ++i) {
        const auto& f = reference_[std::min(frame + i * horizon_stride, reference_.size() - 1)];
        current = std::copy(f.q.begin(), f.q.end(), current);
        current = std::copy(f.dq.begin(), f.dq.end(), current);
    }
    const auto [w, x, y, z] = normalized(state.pelvis_quaternion);
    const auto local = product(Quaternion{w, -x, -y, -z}, alignment_);
    for (std::size_t i = 0; i < horizon_count; ++i) {
        const auto& f = reference_[std::min(frame + i * horizon_stride, reference_.size() - 1)];
        const auto [a, b, c, d] = product(local, f.quat);
        const std::array<double, 6> rot{1-2*(c*c+d*d), 2*(b*c-a*d),
                                       2*(b*c+a*d), 1-2*(b*b+d*d),
                                       2*(b*d-a*c), 2*(c*d+a*b)};
        current = std::copy(rot.begin(), rot.end(), current);
    }
    if (!std::all_of(obs.begin(), obs.end(), [](float value) { return std::isfinite(value); })) {
        throw std::runtime_error("non-finite tracking observation");
    }
    return obs;
}

Joints MotionTrack::target(const State& state, std::size_t frame) {
    const auto obs = observe(state, frame);
    previous_action_ = actor_->infer(obs.data(), frame);
    Joints out{};
    for (std::size_t i = 0; i < motor_count; ++i) {
        out[i] = home_[i] + scale_[i] * previous_action_[i];
        if (!std::isfinite(out[i])) {
            throw std::runtime_error("non-finite tracking target");
        }
    }
    return out;
}

void MotionTrack::check_parity(const std::filesystem::path& path) {
    std::ifstream file(path);
    std::size_t count = 0;
    if (!(file >> count) || count != 12) {
        throw std::runtime_error("expected 12 tracking parity samples");
    }
    float obs_error = 0, target_error = 0;
    for (std::size_t frame = 0; frame < count; ++frame) {
        State state{};
        Joints expected{};
        std::array<float, tracking_width> expected_obs{};
        read_values(file, state.pelvis_quaternion);
        read_values(file, state.pelvis_gyro);
        read_values(file, state.q);
        read_values(file, state.dq);
        read_values(file, expected_obs);
        read_values(file, expected);
        if (frame == 0) {
            begin(state);
        }
        const auto obs = observe(state, frame);
        obs_error = std::max(obs_error, error(obs, expected_obs));
        previous_action_ = actor_->infer(obs.data(), frame);
        Joints targets{};
        for (std::size_t j = 0; j < motor_count; ++j) {
            targets[j] = home_[j] + scale_[j] * previous_action_[j];
        }
        target_error = std::max(target_error, error(targets, expected));
    }
    std::cout << "MotionTracking parity: max obs error " << obs_error
              << ", max target error " << target_error << '\n';
    if (obs_error > 2e-4f || target_error > 2e-4f) {
        throw std::runtime_error("tracking policy parity check failed");
    }
}
}  // namespace g1
