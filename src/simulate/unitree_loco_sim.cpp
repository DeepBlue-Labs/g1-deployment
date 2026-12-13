#include "simulate/unitree_loco_sim.h"
#include "simulate/simulation.h"
#include "simulate/stand_up.h"
#include "FSM/CtrlFSM.h"
#include "FSM/UnitreeFlow.h"
#ifdef G1_HAS_VIEWER
#include "simulate/viewer.h"
#include <thread>
#endif
#include <iostream>
#include <stdexcept>

namespace g1 {
void simulate_unitree(const std::filesystem::path& root, const Deployment& config,
                      Policy& policy, const JointConfig& joints, const LoadedMotions& motions,
                      bool interactive, bool cycle, float seconds, Twist velocity) {
    const auto [recovery, proxy] = load_unitree_proxy(root);
    const auto recovery_joints = load_joints(recovery.joints);
    const auto proxy_joints = load_joints(proxy.joints);
    for (std::size_t i = 0; i < motor_count; ++i)
        if (joints[i].name != proxy_joints[i].name || joints[i].name != recovery_joints[i].name)
            throw std::runtime_error("proxy joint order mismatch");
    std::unique_ptr<Policy> recovery_actor;
    if (recovery.model != config.loco.model) {
        recovery_actor = open_policy(recovery.model, tensor_shape(recovery.kind));
        check_policy(*recovery_actor, backend_name(), recovery_joints, recovery.fixture, recovery.kind);
    }
    StandUp stand(recovery_actor ? *recovery_actor : policy, recovery_joints);
    std::cout << "Local AMP get-up: " << recovery.model.filename() << '\n';
    auto actor = open_policy(proxy.model, tensor_shape(proxy.kind));
    std::cout << "Local SAC walk proxy (no SDK): " << proxy.model.filename() << '\n';
    check_policy(*actor, backend_name(), proxy_joints, proxy.fixture, proxy.kind);
    CtrlFSM internal(*actor, proxy_joints, proxy.kind, motions.slots());
    CtrlFSM user(policy, joints, config.loco.kind, motions.slots());
    Simulation sim(recovery.scene, recovery_joints, recovery.kind, true);
    sim.reset_supine();
    const auto start = sim.position();
    if (start[2] > 0.20 || upright(sim.state())) throw std::runtime_error("invalid supine reset");
    std::cout << "Supine, initial pelvis height " << start[2] << " m\n";
    UnitreeFlow flow(UnitreeFlow::Platform::simulation);
    unsigned stand_ticks = 0;
    Mode mode = Mode::passive;
    Command last{};
    int slot = 0;
    for (std::size_t i = 0; i < config.motions.size(); ++i)
        if (config.motions[i].name == "primary") slot = static_cast<int>(i);
    if (cycle && motions.storage.empty()) throw std::runtime_error("handoff cycle needs a motion");
    const int play = 350;
    const int frames = cycle ? int(motions.storage[slot]->frame_count()) : 0;
    const int back = play + frames + 100;
    const int sac_play = back + 65;
    const int end = cycle ? sac_play + frames + 100 : 1 + int(seconds * 1000 / policy_ms);
    bool returned = false, took = false;
#ifdef G1_HAS_VIEWER
    std::unique_ptr<Viewer> viewer;
    std::mutex mutex;
    auto next = std::chrono::steady_clock::now();
    if (interactive) viewer = std::make_unique<Viewer>(sim.model(), config, false, true);
#else
    if (interactive) throw std::runtime_error("build with G1_VIEWER for interactive simulation");
#endif
    std::cout << "1 stand, 2 internal walk, 3 user policy, 4 internal walk, 0 zero, Space reset\n";
    for (int tick = 0; interactive || tick < end; ++tick) {
        Input input{};
        if (interactive) {
#ifdef G1_HAS_VIEWER
            if (!viewer->poll()) break;
            input = viewer->controls(mode, sim, mutex);
#endif
        } else {
            input.stand = tick == 1;
            input.walk = tick == 106;
            if (cycle) {
                // Alternate both controllers at speed, then clear the command for Motion.
                if ((tick >= 110 && tick < play) || (tick >= back - 45 && tick < sac_play))
                    input.velocity = {0.3f, 0, 0};
                input.takeover = tick == 175 || tick == 260;
                input.give_back = tick == 218 || tick == back;
                if (tick == play || tick == sac_play) input.motion_slot = slot;
            } else if (tick >= 145) {
                input.takeover = tick == 145;
                input.velocity = velocity;
            }
        }
        const auto state = sim.state();
        const bool rising = flow.mode() == Mode::unitree_stand;
        if (rising && !stand.ready()) input.walk = false;
        if ((rising && !stand.ready() && stand_ticks >= 6000 / policy_ms) ||
            (!rising && flow.mode() != Mode::passive && !upright(state))) {
            if (!interactive) throw std::runtime_error("lost balance at " + std::to_string(sim.time()));
            input.stop = true;
        }
        const auto event = flow.request(input, mode != Mode::motion_demo);
        if (event == Transfer::none && (input.takeover || input.give_back) && !interactive)
            throw std::runtime_error("scripted transfer rejected");
        switch (event) {
            case Transfer::stand:
                stand.reset();
                stand_ticks = 0;
                break;
            case Transfer::walk:
                internal.take_control(last, true);
                break;
            case Transfer::take:
                user.take_control(last, true);
                took = true;
                break;
            case Transfer::give_back:
                internal.take_control(last, true);
                returned = true;
                break;
            case Transfer::stop:
                sim.reset_supine();
                last = {};
                break;
            default: break;
        }
        flow.confirm(event);
        Command cmd{};
        if (flow.user() || flow.mode() == Mode::unitree_velocity) {
            auto& controller = flow.user() ? user : internal;
            const bool pelvis = flow.user() && uses_pelvis_imu(config.loco.kind);
            cmd = controller.step(pelvis ? state : sim.torso_state(), input);
            if (cmd.mode == Mode::passive) throw std::runtime_error("walking controller entered Passive");
            if (cmd.mode == Mode::locomotion) cmd.mode = flow.mode();
        } else if (flow.mode() == Mode::unitree_stand) {
            cmd = stand.run(state, sim.position()[2]);
            ++stand_ticks;
        }
        if (cycle && tick >= play) {
            const bool playing = (tick < play + frames) || (tick >= sac_play && tick < sac_play + frames);
            const Mode walking = tick < back ? Mode::locomotion : Mode::unitree_velocity;
            if (cmd.mode != (playing ? Mode::motion_demo : walking))
                throw std::runtime_error("unexpected motion or return state at " + std::to_string(sim.time()));
        }
        if ((event == Transfer::take || event == Transfer::give_back || event == Transfer::walk) &&
            (cmd.q != last.q || cmd.kp != last.kp || cmd.kd != last.kd))
            throw std::runtime_error("discontinuous policy handoff");
        if (event == Transfer::walk && !interactive && sim.position()[2] < 0.70)
            throw std::runtime_error("stand did not raise the pelvis");
        if (mode != cmd.mode) {
            mode = cmd.mode;
            std::cout << "FSM " << mode_name(mode) << " at " << sim.time()
                      << " s, height " << sim.position()[2] << " m, command "
                      << input.velocity[0] << ' ' << input.velocity[1] << ' ' << input.velocity[2] << std::endl;
        }
        if (mode != Mode::passive) {
            for (int i = 0; i < sim.substeps(); ++i) sim.step(cmd);
            last = cmd;
        }
#ifdef G1_HAS_VIEWER
        if (interactive) {
            const char* status = mode == Mode::passive ? "Supine - press 1" :
                mode == Mode::unitree_stand ? (stand.ready() && stand_ticks >= UnitreeFlow::stand_ticks
                    ? "Standing - press 2" : "Getting up") : mode_name(mode);
            viewer->render(sim, mutex, mode, true, status);
            next += std::chrono::milliseconds(policy_ms);
            next = std::max(next, std::chrono::steady_clock::now());
            std::this_thread::sleep_until(next);
        }
#endif
    }
    if (interactive) return;
    if (!took || (cycle && (!returned || mode != Mode::unitree_velocity)) || !upright(sim.state()))
        throw std::runtime_error("incomplete Unitree handoff simulation");
    const auto pos = sim.position();
    std::cout << "Local MuJoCo " << sim.time() << " s, pelvis delta xy "
              << pos[0] - start[0] << ' ' << pos[1] - start[1] << " m, height " << pos[2] << " m\n";
}
}  // namespace g1
