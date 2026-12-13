#include "FSM/State_Mimic.h"
#include "FSM/FSMState.h"
#include <cmath>
#include <stdexcept>

namespace g1 {
void State_Mimic::enter(const Gesture& motion, const State& state, const Command& last) {
    active = &motion;
    entry = last;
    if (motion.tracking) motion.tracking->begin(state);
}

Command State_Mimic::run(const State& state, const Input&, unsigned tick, const Command& last) {
    Command cmd;
    if (active->tracking) {
        auto& track = *active->tracking;
        const auto target = track.target(state, tick);
        const float mix = transition_mix(tick + 1, 4);
        for (std::size_t i = 0; i < motor_count; ++i) {
            cmd.q[i] = std::clamp(entry.q[i] + mix * (target[i] - entry.q[i]), joints[i].lower, joints[i].upper);
            cmd.kp[i] = entry.kp[i] + mix * (track.kp()[i] - entry.kp[i]);
            cmd.kd[i] = entry.kd[i] + mix * (track.kd()[i] - entry.kd[i]);
        }
    } else {
        cmd = loco.targets(state, {}, 1.0f);
        auto offsets = active->frames.at(tick);
        if (active->correction) {
            const float progress = static_cast<float>(tick) / (active->frame_count() - 1);
            const auto [left, right] = gesture_shoulders;
            const std::array<float, 5> obs{offsets[0], offsets[1], state.q[left] - joints[left].home,
                                           state.q[right] - joints[right].home, progress};
            const auto residual = active->correction->infer(obs.data());
            for (std::size_t j = 0; j < offsets.size(); ++j) {
                if (!std::isfinite(residual[j])) throw std::runtime_error("non-finite gesture correction");
                const float envelope = 4.0f * progress * (1 - progress);
                offsets[j] = std::clamp(offsets[j] + std::clamp(residual[j], -0.04f, 0.04f) * envelope,
                                        -gesture_range, gesture_range);
            }
        }
        const float mix = transition_mix(tick, 30);
        for (std::size_t j = 0; j < offsets.size(); ++j) {
            const auto i = gesture_shoulders[j];
            cmd.q[i] = joints[i].home + offsets[j];
        }
        for (std::size_t i = 0; i < motor_count; ++i) {
            float q = entry.q[i] + mix * (cmd.q[i] - entry.q[i]);
            if (i == gesture_shoulders[0] || i == gesture_shoulders[1]) {
                q = std::clamp(q, last.q[i] - gesture_step, last.q[i] + gesture_step);
            }
            cmd.q[i] = std::clamp(q, joints[i].lower, joints[i].upper);
        }
    }
    cmd.mode = Mode::motion_demo;
    return cmd;
}
}
