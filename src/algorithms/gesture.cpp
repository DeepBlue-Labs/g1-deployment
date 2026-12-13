#include "algorithms/gesture.h"

#include <algorithm>
#include <cmath>
#include <cerrno>
#include <sys/wait.h>
#include <unistd.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace g1 {
namespace {
bool has_extra(std::istream& input) {
    std::string field;
    return bool(input >> field);
}

std::vector<ShoulderOffsets> load_frames(const std::filesystem::path& path) {
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot open gesture reference " + path.string());
    }
    std::vector<ShoulderOffsets> frames;
    std::string line;
    while (std::getline(file, line)) {
        std::istringstream fields(line);
        fields >> std::ws;
        if (fields.eof() || fields.peek() == '#') {
            continue;
        }
        ShoulderOffsets offsets{};
        if (!(fields >> offsets[0] >> offsets[1]) || has_extra(fields) || frames.size() == 1500) {
            throw std::runtime_error("expected at most 1500 gesture rows with two offsets per row");
        }
        for (std::size_t i = 0; i < offsets.size(); ++i) {
            const float previous = frames.empty() ? 0.0f : frames.back()[i];
            if (!std::isfinite(offsets[i]) || std::abs(offsets[i]) > gesture_range ||
                std::abs(offsets[i] - previous) > gesture_step + 1e-6f) {
                throw std::runtime_error("gesture reference exceeds shoulder angle or rate limits");
            }
        }
        frames.push_back(offsets);
    }
    if (file.bad() || frames.size() < 31 || frames.front() != ShoulderOffsets{} ||
        frames.back() != ShoulderOffsets{}) {
        throw std::runtime_error("gesture requires 31 to 1500 frames and zero first/last offsets");
    }
    return frames;
}

void verify_originals(const std::filesystem::path& directory) {
    const pid_t child = fork();
    if (child < 0) throw std::runtime_error("could not start checksum verification");
    if (child == 0) {
        if (chdir(directory.c_str()) == 0)
            execlp("sha256sum", "sha256sum", "--check", "--status", "originals.sha256", nullptr);
        _exit(1);
    }
    int status;
    pid_t waited;
    do { waited = waitpid(child, &status, 0); } while (waited < 0 && errno == EINTR);
    if (waited != child || !WIFEXITED(status) || WEXITSTATUS(status) != 0)
        throw std::runtime_error("motion bundle checksum mismatch: " + directory.string());
}

std::unique_ptr<Gesture> load_gesture(const MotionSlot& slot, const JointConfig& joints) {
    if (joints[gesture_shoulders[0]].name != "left_shoulder_pitch_joint" ||
        joints[gesture_shoulders[1]].name != "right_shoulder_pitch_joint")
        throw std::runtime_error("gesture requires the Unitree DDS shoulder joint layout");
    auto gesture = std::make_unique<Gesture>();
    if (slot.tracking()) {
        const auto bundle = slot.model.parent_path();
        const bool original = bundle.filename() == "motion_wx145_stable_v2_20000";
        if (original || std::filesystem::exists(bundle / "originals.sha256")) verify_originals(bundle);
        gesture->tracking = std::make_unique<MotionTrack>(bundle, slot.reference, joints,
                                                          open_motion_actor(slot.model));
        if (original || std::filesystem::exists(bundle / "tracking.parity.tsv"))
            gesture->tracking->check_parity(bundle / "tracking.parity.tsv");
        return gesture;
    }
    const auto& config = slot.parameters;
    std::ifstream file(config);
    if (!file) {
        throw std::runtime_error("cannot open gesture config " + config.string());
    }
    std::string line, reference, onnx, button;
    while (std::getline(file, line)) {
        std::istringstream fields(line);
        fields >> std::ws;
        if (fields.eof() || fields.peek() == '#') {
            continue;
        }
        std::string key, value;
        if (!(fields >> key >> std::quoted(value)) || value.empty() || has_extra(fields)) {
            throw std::runtime_error("expected one value per gesture config key");
        }
        if (key == "reference" && reference.empty()) {
            reference = value;
        } else if (key == "onnx" && onnx.empty()) {
            onnx = value;
        } else if (key == "remote_button" && button.empty() && (value == "X" || value == "Y")) {
            button = value;
        } else {
            throw std::runtime_error("invalid or duplicate gesture config key " + key);
        }
    }
    if (file.bad() || reference.empty()) throw std::runtime_error("missing gesture reference");
    gesture->frames = load_frames(config.parent_path() / reference);
    if (!onnx.empty()) {
        gesture->correction = open_policy(config.parent_path() / onnx, TensorShape{5, 2});
        const std::array<float, 5> input{};
        const auto output = gesture->correction->infer(input.data());
        if (!std::isfinite(output[0]) || !std::isfinite(output[1])) {
            throw std::runtime_error("gesture ONNX returned a non-finite correction during preflight");
        }
    }
    return gesture;
}
}  // namespace

LoadedMotions load_motions(const Deployment& config, const JointConfig& joints) {
    LoadedMotions result;
    for (const auto& slot : config.motions) {
        auto gesture = load_gesture(slot, joints);
        std::cout << "Motion " << slot.name << ": " << (slot.tracking() ? slot.model : slot.parameters)
                  << ", " << gesture->frame_count() << " frames, " << slot.gamepad << " / " << slot.keyboard
                  << std::endl;
        result.storage.push_back(std::move(gesture));
    }
    return result;
}

std::vector<const Gesture*> LoadedMotions::slots() const {
    std::vector<const Gesture*> result;
    for (const auto& gesture : storage) result.push_back(gesture.get());
    return result;
}
}  // namespace g1
