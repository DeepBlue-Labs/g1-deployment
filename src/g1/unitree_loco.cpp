#include "g1/unitree_loco.h"
#include "g1/dds.h"
#include "FSM/CtrlFSM.h"
#include "FSM/UnitreeFlow.h"

#include <unitree/robot/g1/loco/g1_loco_client.hpp>
#include <atomic>
#include <iostream>

namespace g1 {
namespace {
using namespace dds;
using namespace std::chrono_literals;
using unitree::robot::g1::InternalFsmMode;
using unitree::robot::g1::LocoClient;
constexpr char user_topic[] = "rt/user_lowcmd";
constexpr int user_id = 1000;

void checked(int32_t code, const char* operation) {
    if (code != 0) throw std::runtime_error(std::string(operation) + " failed: " + std::to_string(code));
}

int fsm_id(LocoClient& client) {
    int id = -1;
    checked(client.GetFsmId(id), "GetFsmId");
    return id;
}

bool walking(int id) {
    return id == 500 || id == 501 || id == 801 || id == 802;
}

void confirm_walk(LocoClient& client, const ReadRobot& read) {
    const auto deadline = Clock::now() + 1s;
    int id = -1;
    do {
        State state;
        Input input;
        if (interrupted || !read(state, input) || input.stop || !upright(state))
            throw std::runtime_error("interrupted while waiting for official walking mode");
        id = fsm_id(client);
        if (walking(id)) return;
        std::this_thread::sleep_for(20ms);
    } while (Clock::now() < deadline);
    throw std::runtime_error("official walking mode not confirmed, FSM " + std::to_string(id));
}

// The SDK handoff uses the sport service's user topic, never rt/lowcmd.
// Keep DDS and its watchdog running even when a synchronous RPC blocks.
class UserStream {
public:
    explicit UserStream(const ReadRobot& read) : read_(read) {
        publisher_.InitChannel();
    }
    ~UserStream() { stop(); }
    void start(const Command& hold) {
        failed_ = false;
        stop_ = false;
        pending_ = true;
        latest_.put(hold);
        if (!publisher_.Write(to_wire(hold))) throw std::runtime_error("user command priming failed");
        worker_ = std::thread([this] {
            try {
                auto next = Clock::now();
                while (!stop_) {
                    State state;
                    Input input;
                    const auto command = latest_.get();
                    const auto age = Clock::now() - command.time;
                    if (!read_(state, input)) {
                        failed_ = true;
                        break;
                    }
                    if (interrupted || input.stop || !upright(state) || age > (pending_ ? 500ms : watchdog)) {
                        failed_ = true;
                    }
                    if (!publisher_.Write(to_wire(failed_ ? damping() : command.value))) failed_ = true;
                    wait_tick(next, std::chrono::milliseconds(motor_ms));
                }
            } catch (...) { failed_ = true; }
        });
    }
    void update(const Command& command) {
        latest_.put(command);
        pending_ = false;
    }
    void verify() const {
        if (failed_) throw std::runtime_error("user stream stopped by state, remote or command watchdog");
    }
    void stop() {
        stop_ = true;
        if (worker_.joinable()) worker_.join();
    }
private:
    const ReadRobot& read_;
    ChannelPublisher<LowCmd> publisher_{user_topic};
    Latest<Command> latest_;
    std::atomic<bool> stop_{false}, pending_{false}, failed_{false};
    std::thread worker_;
};
}  // namespace

void run_unitree_loco(const Deployment& config, Policy& policy, const JointConfig& joints,
                      const LoadedMotions& motions, const ReadRobot& read) {
    LocoClient client;
    client.SetTimeout(0.2f);
    client.Init();
    const int initial = fsm_id(client);
    if (initial == user_id) throw std::runtime_error("G1 is already in user control");
    std::cout << "Official FSM " << initial << ", L2+Up stand, R2+A walk, R2+Right user, "
                 "R2+Left internal, L2+B damp" << std::endl;
    UnitreeFlow flow;
    CtrlFSM user(policy, joints, config.loco.kind, motions.slots());
    UserStream stream(read);
    bool active = false, requested = false;
    auto cleanup = [&] {
        if (requested) {
            stream.update(damping());
            const auto status = client.SwitchToInternalCtrl(InternalFsmMode::PASSIVE);
            stream.stop();
            checked(status, "restore internal PASSIVE");
            if (fsm_id(client) == user_id) throw std::runtime_error("G1 still in user control");
            requested = false;
        } else if (active) {
            checked(client.Damp(), "Damp");
        }
        active = false;
    };
    try {
        auto next = Clock::now(), check_at = next, send_at = next;
        Mode last = Mode::passive;
        while (!interrupted) {
            State state;
            Input input;
            if (!read(state, input)) throw std::runtime_error("missing or stale G1 state");
            if (!upright(state)) input.stop = true;
            const auto event = flow.request(input, user.can_start_demo());
            if (event == Transfer::stop) {
                cleanup();
            } else if (event == Transfer::stand) {
                const int id = fsm_id(client);
                if (id == user_id) throw std::runtime_error("user control already occupied");
                active = true;
                if (!walking(id)) checked(client.StandUp(), "StandUp");
                else checked(client.StopMove(), "StopMove");
            } else if (event == Transfer::walk) {
                if (!walking(fsm_id(client))) checked(client.Start(), "Start");
                confirm_walk(client, read);
                send_at = Clock::now();
            } else if (event == Transfer::take) {
                checked(client.StopMove(), "StopMove");
                if (!walking(fsm_id(client))) throw std::runtime_error("official walking mode required");
                if (!read(state, input) || input.stop || input.velocity != Twist{} || interrupted)
                    throw std::runtime_error("state changed during handoff");
                const auto hold = measured_hold(state, joints);
                stream.start(hold);
                requested = true;
                checked(client.SwitchToUserCtrl(), "SwitchToUserCtrl");
                std::this_thread::sleep_for(100ms);
                stream.verify();
                if (fsm_id(client) != user_id) throw std::runtime_error("official FSM did not confirm ID 1000");
                stream.verify();
                if (!read(state, input) || input.stop || !upright(state) || interrupted ||
                    input.velocity != Twist{} || input.motion_slot >= 0)
                    throw std::runtime_error("unsafe handoff");
                user.take_control(hold);
                check_at = Clock::now() + 100ms;
            } else if (event == Transfer::give_back) {
                stream.verify();
                checked(client.SwitchToInternalCtrl(InternalFsmMode::WALKRUN), "restore WALKRUN");
                stream.stop();
                confirm_walk(client, read);
                requested = false;
                send_at = Clock::now();
            }
            flow.confirm(event);
            Mode mode = flow.mode();
            if (flow.user()) {
                stream.verify();
                if (Clock::now() >= check_at) {
                    if (fsm_id(client) != user_id) throw std::runtime_error("lost user control");
                    check_at = Clock::now() + 100ms;
                    if (!read(state, input) || input.stop || interrupted)
                        throw std::runtime_error("state changed during ownership check");
                }
                const auto begin = Clock::now();
                const auto cmd = user.step(state, input);
                if (cmd.mode == Mode::passive || Clock::now() - begin > std::chrono::milliseconds(policy_ms))
                    throw std::runtime_error("user policy stopped or exceeded 20 ms");
                stream.verify();
                stream.update(cmd);
                mode = cmd.mode;
            } else if (mode == Mode::unitree_velocity && Clock::now() >= send_at) {
                if (!walking(fsm_id(client))) throw std::runtime_error("official walking mode lost");
                if (!read(state, input) || input.stop || !upright(state) || interrupted)
                    throw std::runtime_error("state changed before velocity command");
                const auto [vx, vy, wz] = input.velocity;
                checked(client.SetVelocity(vx, vy, wz, 0.15f), "SetVelocity");
                send_at = Clock::now() + 50ms;
            }
            if (last != mode) {
                std::cout << "FSM " << mode_name(mode) << std::endl;
                last = mode;
            }
            wait_tick(next, std::chrono::milliseconds(policy_ms));
        }
    } catch (...) {
        try { cleanup(); }
        catch (const std::exception& e) { std::cerr << "Return to internal control failed: " << e.what() << '\n'; }
        throw;
    }
    cleanup();
}
}  // namespace g1
