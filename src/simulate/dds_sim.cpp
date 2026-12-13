#include "g1/dds.h"
#include "simulate/simulation.h"

#ifdef G1_HAS_VIEWER
#include "simulate/viewer.h"
#endif

#include <atomic>
#include <exception>
#include <iostream>
#include <optional>

namespace {
using namespace g1;
using namespace g1::dds;

float number(const char* text) {
    std::size_t consumed;
    const std::string value(text);
    const float result = std::stof(value, &consumed);
    if (consumed != value.size() || !std::isfinite(result)) {
        throw std::runtime_error("invalid number: " + value);
    }
    return result;
}

struct Replay {
    double seconds;
    Twist velocity;
};

struct SimulationLoop {
    std::mutex sim_mutex;
    Latest<Input> controls;
    std::atomic<bool> close{false};
    std::atomic<Mode> mode{Mode::passive};
};

bool has_policy_target(const Command& command, const JointConfig& joints) {
    for (std::size_t i = 0; i < motor_count; ++i) {
        if (std::abs(command.q[i] - joints[i].home) > 0.01f) {
            return true;
        }
    }
    return false;
}

void bridge(Simulation& sim, const JointConfig& joints, const std::optional<Replay>& replay,
            SimulationLoop& loop, const Deployment& config) {
    Latest<Command> commands;
    ChannelSubscriber<LowCmd> subscriber(command_topic);
    subscriber.InitChannel([&commands](const void* ptr) {
        const auto& message = *static_cast<const LowCmd*>(ptr);
        if (message.mode_machine() != mode_machine || message.mode_pr() != 0 ||
            message.crc() != checksum(message)) {
            return;
        }
        Command cmd{};
        for (std::size_t i = 0; i < motor_count; ++i) {
            const auto& motor = message.motor_cmd()[i];
            if (motor.mode() != 1 || motor.dq() != 0 || motor.tau() != 0 ||
                !std::isfinite(motor.q()) || !std::isfinite(motor.kp()) || !std::isfinite(motor.kd())) {
                return;
            }
            cmd.q[i] = motor.q();
            cmd.kp[i] = motor.kp();
            cmd.kd[i] = motor.kd();
        }
        commands.put(cmd);
    }, 1);
    ChannelPublisher<LowState> low(state_topic);
    ChannelPublisher<Imu> torso(torso_topic);
    low.InitChannel();
    torso.InitChannel();

    LowState message{};
    message.mode_machine() = mode_machine;
    const auto publish = [&](const State& state, const Input& controls) {
        const uint16_t buttons = controls.stop ? (l2 | b) :
                                 (controls.stand ? (l2 | up) : 0) | (controls.walk ? (r2 | a) : 0) |
                                 (controls.motion_slot >= 0 ? config.motions.at(controls.motion_slot).mask : 0);
        const auto imu = imu_message(state);
        message.imu_state().quaternion() = state.pelvis_quaternion;
        message.imu_state().gyroscope() = state.pelvis_gyro;
        message.wireless_remote() = virtual_remote(
            buttons, controls.stop ? Twist{} : controls.velocity, policy_limits(config.loco.kind));
        message.tick() += 7;
        for (std::size_t i = 0; i < motor_count; ++i) {
            message.motor_state()[i].q() = state.q[i];
            message.motor_state()[i].dq() = state.dq[i];
        }
        message.crc() = checksum(message);
        torso.Write(imu);
        low.Write(message);
    };

    auto next = Clock::now();
    Clock::time_point first_command{}, stop_until{};
    const auto initial_position = sim.position();
    const auto period = std::chrono::round<std::chrono::nanoseconds>(
        std::chrono::duration<double>(sim.timestep()));
    bool stepped = false, observed_policy = false;
    State state{};
    std::cout << "Waiting for g1_ctrl --sim on lo" << std::endl;
    while (!interrupted && !loop.close.load()) {
        const auto command = commands.get();
        const auto now = Clock::now();
        const bool fresh = command.fresh(now);
        if (first_command == Clock::time_point{} && fresh) {
            first_command = now;
            std::cout << (replay ? "Controller connected; replaying virtual remote"
                                 : "Controller connected; focus MuJoCo and press 1 to stand")
                      << std::endl;
        }
        if (first_command != Clock::time_point{} && !fresh) {
            throw std::runtime_error("rt/lowcmd expired during simulation");
        }
        const bool active = fresh && command.value.kp[0] > 0.0f;
        Input controls{};
        {
            const std::lock_guard<std::mutex> lock(loop.sim_mutex);
            state = sim.state();
            if (replay) {
                if (sim.time() >= replay->seconds) {
                    if (!observed_policy) {
                        throw std::runtime_error("no policy joint targets observed");
                    }
                    const auto end = sim.position();
                    std::cout << "DDS MuJoCo " << sim.time() << " s, pelvis delta xy "
                              << end[0] - initial_position[0] << ' ' << end[1] - initial_position[1]
                              << " m, final height " << end[2] << " m\n";
                    break;
                }
                const double elapsed = first_command == Clock::time_point{} ? 0.0 :
                                       std::chrono::duration<double>(now - first_command).count();
                controls.stand = elapsed >= 0.3 && elapsed < 0.6;
                controls.walk = elapsed >= 2.6 && elapsed < 2.9;
                if (sim.time() >= 0.5) {
                    controls.velocity = replay->velocity;
                }
                stepped |= elapsed >= 2.6 && active;
                if (stepped) {
                    if (!upright(state) || !active) {
                        throw std::runtime_error("controller entered Passive or simulated robot fell");
                    }
                    observed_policy |= has_policy_target(command.value, joints);
                }
                if (elapsed > 4.0 && !observed_policy) {
                    throw std::runtime_error("controller never reached Velocity");
                }
            } else {
                const auto manual = loop.controls.get();
                if (manual.fresh(now)) {
                    controls = manual.value;
                }
                if (controls.stop || (stepped && (!active || !upright(state)))) {
                    stop_until = now + 200ms;
                    if (stepped) {
                        const auto end = sim.position();
                        std::cout << "Simulation reset at " << sim.time()
                                  << " s, pelvis xy " << end[0] << ' ' << end[1] << " m" << std::endl;
                        sim.reset();
                        state = sim.state();
                        stepped = false;
                    }
                }
                if (now < stop_until) {
                    controls = {false, false, true, {}};
                } else if (active && has_policy_target(command.value, joints)) {
                    // FixStand holds the suspended guard keyframe. Release when policy targets arrive.
                    stepped = true;
                }
            }
            loop.mode.store(stepped ? Mode::locomotion : active ? Mode::fix_stand : Mode::passive);
            if (stepped) {
                sim.step(command.value);
            }
        }
        publish(state, controls);
        wait_tick(next, period);
    }

    if (first_command != Clock::time_point{} && !interrupted) {
        for (int i = 0; i < 30; ++i) {
            publish(state, Input{false, false, true, {}});
            wait_tick(next, period);
        }
    }
}

#ifdef G1_HAS_VIEWER
void show_simulation(Simulation& sim, const JointConfig& joints, const std::optional<Replay>& replay,
                     const Deployment& config) {
    Viewer viewer(sim.model(), config);
    SimulationLoop loop;
    std::exception_ptr failure;
    std::thread worker([&] {
        try {
            bridge(sim, joints, replay, loop, config);
        } catch (...) {
            failure = std::current_exception();
        }
        loop.close.store(true);
    });
    auto next_frame = Clock::now();
    while (!interrupted && !loop.close.load() && viewer.poll()) {
        if (!replay) {
            loop.controls.put(viewer.controls(loop.mode.load(), sim, loop.sim_mutex));
        }
        const auto now = Clock::now();
        if (now >= next_frame) {
            viewer.render(sim, loop.sim_mutex, loop.mode.load(), !replay);
            next_frame = now + 16ms;
        }
        std::this_thread::sleep_for(2ms);
    }
    loop.close.store(true);
    worker.join();
    if (failure) {
        std::rethrow_exception(failure);
    }
}
#endif
}  // namespace

int main(int argc, char** argv) {
    try {
        const auto options = parse_launch_options(argc, argv);
        const bool viewer = argc >= 3 && std::string_view(argv[2]) == "--viewer";
        const int first = viewer ? 3 : 2;
        const bool scripted = argc == first + 4;
        if (argc < 2 || (argc != first && !scripted)) {
            std::cerr << "Usage: g1_sim_dds ROOT [--viewer] [SECONDS VX VY WZ] [--config YAML] [--policy MODEL] [--motion [SLOT=]PACKAGE]...\n";
            return 2;
        }
        const std::filesystem::path root(argv[1]);
        const auto config = load_deployment(root, options, true);
        const auto& files = config.loco;
        std::optional<Replay> replay;
        if (!viewer || scripted) {
            const auto seconds = scripted ? number(argv[first]) : 12.0f;
            if (seconds < 4.0f || seconds > 300.0f) {
                throw std::runtime_error("simulation duration must be 4 to 300 seconds");
            }
            const auto velocity = scripted ? bounded_twist({number(argv[first + 1]), number(argv[first + 2]),
                                                             number(argv[first + 3])}, files.kind)
                                           : Twist{0.3f, 0.0f, 0.0f};
            replay = Replay{seconds, velocity};
        }
        install_signals();
        connect("lo", true);
        const auto joints = load_joints(files.joints);
        Simulation sim(files.scene, joints, files.kind);
        if (viewer) {
#ifdef G1_HAS_VIEWER
            show_simulation(sim, joints, replay, config);
#else
            throw std::runtime_error("viewer was disabled when building g1_sim_dds");
#endif
        } else {
            SimulationLoop loop;
            bridge(sim, joints, replay, loop, config);
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
