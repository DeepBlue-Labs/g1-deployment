#include "FSM/CtrlFSM.h"
#include "g1/dds.h"
#include "g1/controller.h"
#include "g1/unitree_loco.h"
#include "algorithms/gesture.h"

#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>

#include <algorithm>
#include <atomic>
#include <exception>
#include <iostream>

namespace {
using namespace g1;
using namespace g1::dds;

struct Snapshot {
    Sample<LowState> low;
    Sample<Imu> torso;
    PolicyKind kind;
    VelocityLimits limits;
    bool ready(Clock::time_point now) const {
        return low.fresh(now) && (uses_pelvis_imu(kind) || torso.fresh(now)) &&
               low.value.mode_machine() == mode_machine;
    }
    State state() const {
        return from_wire(low.value, uses_pelvis_imu(kind) ? low.value.imu_state() : torso.value);
    }
    Input controls() const { return input(low.value.wireless_remote(), limits); }
};

class RobotState {
public:
    explicit RobotState(PolicyKind kind, bool simulation = false)
        : kind_(kind), limits_(simulation ? policy_limits(kind) : joystick_limits) {
        low_sub_.InitChannel([this](const void* ptr) {
            const auto& message = *static_cast<const LowState*>(ptr);
            if (message.crc() == checksum(message)) {
                low_.put(message);
            }
        }, 1);
        if (!uses_pelvis_imu(kind)) {
            torso_sub_.InitChannel([this](const void* ptr) {
                torso_.put(*static_cast<const Imu*>(ptr));
            }, 1);
        }
    }

    Snapshot get() { return {low_.get(), torso_.get(), kind_, limits_}; }

private:
    const PolicyKind kind_;
    const VelocityLimits limits_;
    Latest<LowState> low_;
    Latest<Imu> torso_;
    ChannelSubscriber<LowState> low_sub_{state_topic};
    ChannelSubscriber<Imu> torso_sub_{torso_topic};
};

void ensure_free_channel(const char* topic) {
    std::atomic<bool> occupied{false};
    ChannelSubscriber<LowCmd> monitor(topic);
    monitor.InitChannel([&](const void*) { occupied.store(true); }, 1);
    std::this_thread::sleep_for(1s);
    if (occupied.load()) {
        throw std::runtime_error("another controller is transmitting " + std::string(topic));
    }
}

Snapshot wait_for_state(RobotState& robot) {
    const auto deadline = Clock::now() + 8s;
    while (!interrupted && Clock::now() < deadline) {
        const auto snapshot = robot.get();
        const auto now = Clock::now();
        if (snapshot.low.fresh(now) && snapshot.low.value.mode_machine() != mode_machine) {
            throw std::runtime_error("expected G1-29DoF mode_machine=5, received " +
                                     std::to_string(snapshot.low.value.mode_machine()));
        }
        if (snapshot.ready(now)) {
            return snapshot;
        }
        std::this_thread::sleep_for(5ms);
    }
    throw std::runtime_error("no fresh CRC-valid G1 state and required IMU within 8 s");
}

void release_control_ownership() {
    constexpr int max_attempts = 3;
    constexpr auto poll_interval = 50ms;
    constexpr auto release_wait = 1s;
    unitree::robot::b2::MotionSwitcherClient client;
    client.SetTimeout(2.0f);
    client.Init();
    std::string form, mode;
    const auto check_mode = [&] {
        if (interrupted) {
            throw std::runtime_error("control ownership release interrupted");
        }
        const auto check = client.CheckMode(form, mode);
        if (check != 0) {
            throw std::runtime_error("MotionSwitcher CheckMode failed: " + std::to_string(check));
        }
    };

    check_mode();
    for (int attempt = 1; !mode.empty() && attempt <= max_attempts; ++attempt) {
        if (interrupted) {
            throw std::runtime_error("control ownership release interrupted");
        }
        std::cout << "MotionSwitcher: releasing active mode " << mode
                  << " (attempt " << attempt << '/' << max_attempts << ')' << std::endl;
        const auto release = client.ReleaseMode();
        if (release != 0) {
            throw std::runtime_error("MotionSwitcher ReleaseMode failed: " + std::to_string(release));
        }
        const auto deadline = Clock::now() + release_wait;
        while (true) {
            check_mode();
            const auto now = Clock::now();
            if (mode.empty() || now >= deadline) {
                break;
            }
            std::this_thread::sleep_until(std::min(deadline, now + poll_interval));
        }
    }
    if (interrupted) {
        throw std::runtime_error("control ownership release interrupted");
    }
    if (!mode.empty()) {
        throw std::runtime_error("MotionSwitcher did not confirm ownership was released; active mode: " +
                                 mode);
    }
    std::cout << "MotionSwitcher: control ownership is free" << std::endl;
}

class PolicyLoop {
public:
    PolicyLoop(RobotState& robot, Policy& policy, const JointConfig& joints, PolicyKind kind,
               const Deployment& config, const LoadedMotions& motions)
        : worker_([this, &robot, &policy, &joints, kind, &config, &motions] {
            try {
                CtrlFSM controller(policy, joints, kind, motions.slots());
                auto next = Clock::now();
                while (!stop_.load()) {
                    const auto snapshot = robot.get();
                    const auto started = Clock::now();
                    Command cmd = damping();
                    if (reset_.exchange(false)) {
                        controller.step(State{}, Input{false, false, true, {}});
                    } else if (snapshot.ready(started)) {
                        auto controls = snapshot.controls();
                        const auto pad = decode(snapshot.low.value.wireless_remote());
                        if (pad.present) controls.motion_slot = config.gamepad_slot(pad.buttons);
                        cmd = controller.step(snapshot.state(), controls);
                    } else {
                        controller.step(State{}, Input{false, false, true, {}});
                    }
                    if (Clock::now() - started > std::chrono::milliseconds(policy_ms)) {
                        throw std::runtime_error("policy exceeded its 20 ms deadline");
                    }
                    output_.put(cmd);
                    wait_tick(next, std::chrono::milliseconds(policy_ms));
                }
            } catch (...) {
                fault_ = std::current_exception();
                failed_.store(true);
            }
        }) {}
    ~PolicyLoop() {
        stop_.store(true);
        worker_.join();
    }
    Sample<Command> get() { return output_.get(); }
    void request_passive() { reset_.store(true); }
    bool failed() const { return failed_.load(); }
    void rethrow() const {
        if (failed()) {
            std::rethrow_exception(fault_);
        }
    }

private:
    Latest<Command> output_;
    std::atomic<bool> stop_{false}, failed_{false}, reset_{false};
    std::exception_ptr fault_;
    std::thread worker_;
};

void stream_control(RobotState& robot, Policy& policy, const JointConfig& joints,
                    PolicyKind kind, bool simulation, const Deployment& config, const LoadedMotions& motions) {
    ChannelPublisher<LowCmd> publisher(command_topic);
    publisher.InitChannel();
    PolicyLoop loop(robot, policy, joints, kind, config, motions);
    const auto passive = to_wire(damping());
    auto next = Clock::now();
    const auto started = next;
    bool have_policy_output = false;
    Clock::time_point reset_at{};
    Mode last_mode = Mode::passive;
    const char* fault = nullptr;
    std::exception_ptr publication_error;
    while (!interrupted) {
        const auto snapshot = robot.get();
        const auto output = loop.get();
        const auto now = Clock::now();
        if (snapshot.low.fresh(now) && snapshot.low.value.mode_machine() != mode_machine) {
            fault = "robot mode_machine changed";
            break;
        }
        if (loop.failed()) {
            fault = "inference watchdog";
            break;
        }
        if (!snapshot.ready(now)) {
            const auto pad = decode(snapshot.low.value.wireless_remote());
            if (simulation && last_mode == Mode::passive && pad.present && held(pad.buttons, l2 | b)) {
                break;
            }
            fault = "state watchdog";
            break;
        }
        have_policy_output = have_policy_output || output.fresh(now);
        if (!output.fresh(now) && (have_policy_output || now - started >= watchdog)) {
            fault = "policy output expired";
            break;
        }
        const auto controls = snapshot.controls();
        const bool safe = !controls.stop && upright(snapshot.state());
        if (!safe) {
            loop.request_passive();
            reset_at = now;
        }
        if (output.time > reset_at && output.value.mode == Mode::passive) {
            reset_at = {};
        }
        const bool active = output.fresh(now) && safe && reset_at == Clock::time_point{};
        const auto mode = active ? output.value.mode : Mode::passive;
        if (mode != last_mode) {
            const char* name = mode == Mode::locomotion ? "Velocity" :
                               mode == Mode::fix_stand ? "FixStand" :
                               mode == Mode::motion_demo ? "Mimic" :
                               "Passive";
            std::cout << "FSM " << name << std::endl;
            last_mode = mode;
        }
        try {
            if (!publisher.Write(active ? to_wire(output.value) : passive)) {
                fault = "DDS command publication failed";
                break;
            }
        } catch (...) {
            publication_error = std::current_exception();
            break;
        }
        wait_tick(next, std::chrono::milliseconds(motor_ms));
    }

    // Flush damping before waiting for the policy thread, which may be inside CUDA.
    for (int i = 0; i < 100; ++i) {
        const auto low = robot.get().low;
        if (low.value.mode_machine() != mode_machine) {
            break;
        }
        try {
            publisher.Write(passive);
        } catch (...) {
            if (!publication_error) {
                publication_error = std::current_exception();
            }
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(motor_ms));
    }
    loop.rethrow();
    if (publication_error) {
        std::rethrow_exception(publication_error);
    }
    if (fault) {
        throw std::runtime_error(fault);
    }
}
}  // namespace

namespace g1 {
int probe_robot(const std::string& interface, PolicyKind kind) {
    connect(interface, false);
    RobotState robot(kind);
    const auto snapshot = wait_for_state(robot);
    const bool imu_upright = upright(snapshot.state());
    const bool remote_present = decode(snapshot.low.value.wireless_remote()).present;
    std::cout << "G1 mode_machine=" << int(snapshot.low.value.mode_machine())
              << (uses_pelvis_imu(kind) ? ", pelvis IMU upright=" : ", torso IMU upright=")
              << imu_upright
              << ", remote present=" << remote_present << '\n';
    return imu_upright && remote_present ? 0 : 1;
}

void run_dds(const std::string& interface, bool simulation, const Deployment& config,
             Policy& policy, const JointConfig& joints, const LoadedMotions& motions, bool unitree) {
    connect(interface, simulation);
    if (!simulation && !unitree) {
        release_control_ownership();
    }
    ensure_free_channel(unitree ? "rt/user_lowcmd" : command_topic);
    RobotState robot(config.loco.kind, simulation);
    const auto first = wait_for_state(robot);
    if (interrupted) {
        return;
    }
    if (!simulation && (!upright(first.state()) ||
                        !decode(first.low.value.wireless_remote()).present)) {
        throw std::runtime_error("the robot must be upright with a paired Unitree wireless controller");
    }
    if (unitree) {
        run_unitree_loco(config, policy, joints, motions, [&](State& state, Input& controls) {
            const auto snapshot = robot.get();
            if (!snapshot.ready(Clock::now())) return false;
            state = snapshot.state();
            controls = snapshot.controls();
            const auto pad = decode(snapshot.low.value.wireless_remote());
            if (!pad.present) return false;
            controls.motion_slot = config.gamepad_slot(pad.buttons);
            controls.takeover = held(pad.buttons, buttons::r2 | buttons::right);
            controls.give_back = held(pad.buttons, buttons::r2 | buttons::left);
            return true;
        });
        return;
    }
    std::cout << "L2+Up FixStand, R2+A Velocity, L2+B Passive, Ctrl-C exit" << std::endl;
    stream_control(robot, policy, joints, config.loco.kind, simulation, config, motions);
}
}
