#include "FSM/CtrlFSM.h"
#include "simulate/simulation.h"
#include "simulate/unitree_loco_sim.h"
#include "algorithms/gesture.h"
#ifdef G1_HAS_VIEWER
#include "simulate/viewer.h"
#include <thread>
#endif

#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
float number(const char* text) {
    std::size_t read;
    const std::string value(text);
    const float result = std::stof(value, &read);
    if (read != value.size() || !std::isfinite(result)) {
        throw std::runtime_error("invalid number: " + value);
    }
    return result;
}

#ifdef G1_HAS_VIEWER
void show_motion_cycle(g1::Simulation& sim, g1::CtrlFSM& controller, const g1::Deployment& config) {
    using Clock = std::chrono::steady_clock;
    using namespace std::chrono_literals;
    g1::Viewer viewer(sim.model(), config, true);
    std::mutex sim_mutex;
    auto mode = g1::Mode::passive;
    auto next = Clock::now();
    unsigned stand_ticks = 0;
    bool loco_pressed = false;
    bool motion_pressed = false;
    int pending_slot = -1;
    std::cout << "L: Locomotion, see configured motion keys, Space: reset, Esc: close" << std::endl;
    while (viewer.poll()) {
        auto input = viewer.controls(mode, sim, sim_mutex);
        const bool loco_edge = input.walk && !loco_pressed;
        loco_pressed = input.walk;
        input.stand = mode == g1::Mode::passive && loco_edge;
        input.walk = mode == g1::Mode::fix_stand && stand_ticks == 100;
        if (input.motion_slot >= 0 && !motion_pressed &&
            (input.stand || mode == g1::Mode::fix_stand || mode == g1::Mode::locomotion)) {
            pending_slot = input.motion_slot;
        }
        motion_pressed = input.motion_slot >= 0;
        input.motion_slot = controller.can_start_demo() ? pending_slot : -1;
        const auto command = controller.step(sim.state(), input);
        if (command.mode != mode) {
            const char* label = command.mode == g1::Mode::locomotion ? "Locomotion" :
                                command.mode == g1::Mode::motion_demo ? "Motion" :
                                command.mode == g1::Mode::fix_stand ? "FixStand" : "Passive";
            std::cout << "FSM " << label << std::endl;
            mode = command.mode;
            if (mode == g1::Mode::passive) {
                sim.reset();
            }
        }
        if (mode != g1::Mode::fix_stand && mode != g1::Mode::locomotion) {
            pending_slot = -1;
        }
        stand_ticks = mode == g1::Mode::fix_stand ? stand_ticks + 1 : 0;
        if (mode != g1::Mode::passive && mode != g1::Mode::fix_stand) {
            for (int step = 0; step < sim.substeps(); ++step) {
                sim.step(command);
            }
        }
        const char* status =
            mode == g1::Mode::motion_demo ? "Motion playing" :
            pending_slot >= 0
            ? (mode == g1::Mode::fix_stand ? "FixStand - motion queued" : "Locomotion - motion queued")
            : nullptr;
        viewer.render(sim, sim_mutex, mode, true, status);
        next += std::chrono::milliseconds(g1::policy_ms);
        if (next < Clock::now()) {
            next = Clock::now();
        }
        std::this_thread::sleep_until(next);
    }
}
#endif
}

int main(int argc, char** argv) {
    try {
        const auto options = g1::parse_launch_options(argc, argv);
        const std::string_view mode = argc > 1 ? argv[1] : "";
        const bool motion_cycle = mode == "--motion-cycle";
        const bool motion_viewer = mode == "--motion-viewer";
        const bool hybrid = mode == "--unitree-run" || mode == "--unitree-viewer" || mode == "--unitree-cycle";
        if (!(((mode == "--run" || mode == "--unitree-run") && (argc == 3 || argc == 7)) ||
              ((mode == "--check" || motion_cycle || motion_viewer || hybrid) && argc == 3))) {
            std::cerr << "Usage: g1_sim --check ROOT | --run ROOT [SECONDS VX VY WZ] | "
                         "--motion-cycle ROOT | --motion-viewer ROOT\n"
                         "       g1_sim --unitree-viewer ROOT | --unitree-cycle ROOT | "
                         "--unitree-run ROOT [SECONDS VX VY WZ]\n"
                         "Options: [--config YAML] [--policy MODEL] [--motion [SLOT=]PACKAGE]...\n";
            return 2;
        }
        const std::filesystem::path root(argv[2]);
        const auto config = g1::load_deployment(root, options, true);
        const auto& files = config.loco;
        std::cout << "Policy: " << files.model.filename().string() << std::endl;
        const auto joints = g1::load_joints(files.joints);
        auto policy = g1::open_policy(files.model, g1::tensor_shape(files.kind));
        g1::check_policy(*policy, g1::backend_name(), joints, files.fixture, files.kind);
        const auto motions = g1::load_motions(config, joints);
        int replay_slot = 0;
        for (std::size_t i = 0; i < config.motions.size(); ++i)
            if (config.motions[i].name == "primary") replay_slot = static_cast<int>(i);
        const auto* gesture = motions.storage.empty() ? nullptr : motions.storage[replay_slot].get();
        if (motion_cycle && !gesture) throw std::runtime_error("motion cycle requires a configured motion");
        if (mode == "--check") {
            return 0;
        }
        const float seconds = argc == 7 ? number(argv[3])
                            : motion_cycle && gesture ? 12.0f + gesture->frame_count() * g1::policy_ms / 1000.0f
                                                     : 12.0f;
        if (seconds < 4.0f || seconds > 300.0f) {
            throw std::runtime_error("simulation duration must be 4 to 300 seconds");
        }
        const auto twist = argc == 7 ? g1::bounded_twist({number(argv[4]), number(argv[5]), number(argv[6])}, files.kind)
                                     : g1::Twist{0.3f, 0.0f, 0.0f};
        if (hybrid) {
            g1::simulate_unitree(root, config, *policy, joints, motions, mode == "--unitree-viewer",
                                 mode == "--unitree-cycle", seconds, twist);
            return 0;
        }
        g1::Simulation sim(files.scene, joints, files.kind, config.uses_tracking());
        g1::CtrlFSM controller(*policy, joints, files.kind, motions.slots());
        if (motion_viewer) {
#ifdef G1_HAS_VIEWER
            show_motion_cycle(sim, controller, config);
            return 0;
#else
            throw std::runtime_error("the motion viewer requires a sim build with G1_VIEWER enabled");
#endif
        }
        const auto start = sim.position();
        constexpr int walk_start = 110;
        constexpr int demo_start = walk_start + 4000 / g1::policy_ms;
        const int demo_end = demo_start + (gesture ? static_cast<int>(gesture->frame_count()) : 0);
        const int second_demo_start = demo_end + 4000 / g1::policy_ms;
        const int demo_stop = second_demo_start + 400 / g1::policy_ms;
        const bool tracking = gesture && gesture->tracking;
        unsigned active_ticks = 0;
        unsigned demo_frames = 0;
        bool motion_stop_confirmed = false;
        g1::Command previous;
        std::array<double, 3> resume_position{};
        for (int tick = 0; sim.time() + 1e-8 < seconds; ++tick) {
            g1::Input input{};
            input.stand = tick == 1;
            input.walk = tick == walk_start;
            if (tick >= 135 || files.kind == g1::PolicyKind::tienkung_v9) {
                input.velocity = twist;
            }
            if (motion_cycle) {
                input.motion_slot = tick == demo_start || tick == second_demo_start ? replay_slot : -1;
                input.stop = tick == demo_stop;
                constexpr int gesture_settle_ticks = 1200 / g1::policy_ms;
                const bool legacy_settling = !tracking &&
                    ((tick >= demo_start - gesture_settle_ticks && tick < demo_end) ||
                     tick >= second_demo_start - gesture_settle_ticks);
                input.velocity = legacy_settling || (tick >= demo_start && tick <= demo_end) ? g1::Twist{} : twist;
            }
            const auto command = controller.step(sim.state(), input);
            auto expected = g1::Mode::locomotion;
            if (motion_cycle && ((tick >= demo_start && tick < demo_end) ||
                                 (tick >= second_demo_start && tick < demo_stop))) {
                expected = g1::Mode::motion_demo;
            }
            if (input.stop) {
                const auto passive = g1::damping();
                if (previous.mode != g1::Mode::motion_demo || command.mode != passive.mode ||
                    command.kp != passive.kp || command.kd != passive.kd) {
                    throw std::runtime_error("stop during playback did not select damping");
                }
                motion_stop_confirmed = true;
                std::cout << "MotionDemo -> Passive on stop at " << sim.time() << " s\n";
                break;
            }
            if (tick >= walk_start && command.mode != expected) {
                throw std::runtime_error("unexpected controller mode at t=" + std::to_string(sim.time()));
            }
            if (motion_cycle && command.mode != previous.mode && tick >= demo_start) {
                if (command.mode == g1::Mode::locomotion) {
                    resume_position = sim.position();
                    std::cout << "MotionDemo -> Locomotion after " << demo_frames << " frames\n";
                } else {
                    std::cout << (tracking ? "Locomotion -> MotionTracking" : "Locomotion -> MotionDemo")
                              << " at " << sim.time() << " s\n";
                }
                if (tracking && command.mode == g1::Mode::motion_demo) {
                    if (command.q == previous.q) {
                        throw std::runtime_error("motion trigger did not apply the first tracking target");
                    }
                } else if (command.q != previous.q || command.kp != previous.kp || command.kd != previous.kd) {
                    throw std::runtime_error("joint command jumped at motion transition");
                }
            }
            if (tick >= demo_start && tick < demo_end && command.mode == g1::Mode::motion_demo) {
                ++demo_frames;
            }
            previous = command;
            active_ticks += command.mode == g1::Mode::locomotion;
            for (int substep = 0; substep < sim.substeps(); ++substep) {
                if (tick >= walk_start) {
                    sim.step(command);
                }
            }
        }
        if (motion_cycle) {
            const double resumed_distance = sim.position()[0] - resume_position[0];
            if (!motion_stop_confirmed || resumed_distance < 0.3) {
                throw std::runtime_error("motion cycle did not resume forward walking and stop");
            }
            std::cout << "Forward displacement after resuming: " << resumed_distance << " m\n";
        }
        if (!g1::upright(sim.state())) {
            throw std::runtime_error("robot ended simulation outside upright limits");
        }
        const auto end = sim.position();
        std::cout << "MuJoCo " << sim.time() << " s, " << active_ticks << " policy ticks, "
                  << "pelvis delta xy " << end[0] - start[0] << ' ' << end[1] - start[1]
                  << " m, final height " << end[2] << " m\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
