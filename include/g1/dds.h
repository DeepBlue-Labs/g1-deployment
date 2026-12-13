#pragma once

#include "g1/deploy.h"

#include <unitree/dds_wrapper/common/crc.h>
#include <unitree/idl/hg/IMUState_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <net/if.h>
#include <stdexcept>
#include <thread>

namespace g1::dds {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using LowCmd = unitree_hg::msg::dds_::LowCmd_;
using LowState = unitree_hg::msg::dds_::LowState_;
using Imu = unitree_hg::msg::dds_::IMUState_;
using unitree::robot::ChannelFactory;
using unitree::robot::ChannelPublisher;
using unitree::robot::ChannelSubscriber;
inline constexpr auto command_topic = "rt/lowcmd";
inline constexpr auto state_topic = "rt/lowstate";
inline constexpr auto torso_topic = "rt/secondary_imu";
inline constexpr auto watchdog = 60ms;

inline volatile std::sig_atomic_t interrupted = 0;
inline void interrupt(int) { interrupted = 1; }
inline void install_signals() {
    std::signal(SIGINT, interrupt);
    std::signal(SIGTERM, interrupt);
}

inline void connect(const std::string& interface, bool simulation) {
    const bool loopback = interface == "lo";
    if (loopback != simulation || if_nametoindex(interface.c_str()) == 0) {
        throw std::runtime_error("invalid network interface for selected mode: " + interface);
    }
    ChannelFactory::Instance()->Init(0, interface);
}

template<class T>
uint32_t checksum(const T& message) {
    static_assert(sizeof(T) % sizeof(uint32_t) == 0);
    std::array<uint32_t, sizeof(T) / sizeof(uint32_t)> words{};
    std::memcpy(words.data(), &message, sizeof(T));
    return crc32_core(words.data(), static_cast<uint32_t>(words.size() - 1));
}

template<class T>
struct Sample {
    T value{};
    Clock::time_point time{};
    bool fresh(Clock::time_point now) const {
        return time != Clock::time_point{} && now - time < watchdog;
    }
};

template<class T>
class Latest {
public:
    void put(const T& value) {
        const std::lock_guard<std::mutex> lock(mutex_);
        sample_ = {value, Clock::now()};
    }
    Sample<T> get() {
        const std::lock_guard<std::mutex> lock(mutex_);
        return sample_;
    }
private:
    std::mutex mutex_;
    Sample<T> sample_;
};

struct Joystick {
    uint16_t buttons{};
    float lx{}, rx{}, ly{};
    bool present{};
};

using namespace g1::buttons;
using Remote = std::array<uint8_t, 40>;

inline Joystick decode(const Remote& remote) {
    Joystick pad{};
    std::memcpy(&pad.buttons, remote.data() + 2, sizeof(pad.buttons));
    std::memcpy(&pad.lx, remote.data() + 4, sizeof(pad.lx));
    std::memcpy(&pad.rx, remote.data() + 8, sizeof(pad.rx));
    std::memcpy(&pad.ly, remote.data() + 20, sizeof(pad.ly));
    pad.present = std::any_of(remote.begin(), remote.end(), [](uint8_t byte) { return byte != 0; }) &&
                  std::isfinite(pad.lx) && std::abs(pad.lx) <= 1.1f &&
                  std::isfinite(pad.rx) && std::abs(pad.rx) <= 1.1f &&
                  std::isfinite(pad.ly) && std::abs(pad.ly) <= 1.1f;
    return pad;
}

inline constexpr float dead_zone = 0.08f;
inline float axis(float value) {
    const float magnitude = std::max(std::min(std::abs(value), 1.0f) - dead_zone, 0.0f);
    return std::copysign(magnitude / (1.0f - dead_zone), value);
}
inline bool held(uint16_t buttons, uint16_t mask) { return (buttons & mask) == mask; }

// The loopback bridge and controller must use the same full-scale velocity on each axis.
inline Remote virtual_remote(uint16_t buttons, const Twist& twist, VelocityLimits limits) {
    Remote remote{0xfe, 0xef};
    std::memcpy(remote.data() + 2, &buttons, sizeof(buttons));
    const auto store_axis = [&](std::size_t offset, float value) {
        const float encoded = value == 0 ? 0 :
            std::copysign(dead_zone + std::min(std::abs(value), 1.0f) * (1.0f - dead_zone), value);
        std::memcpy(remote.data() + offset, &encoded, sizeof(encoded));
    };
    store_axis(4, -twist[1] / limits.lateral);
    store_axis(8, -twist[2] / limits.yaw);
    store_axis(20, twist[0] / (twist[0] >= 0 ? limits.forward : limits.backward));
    return remote;
}

inline Input input(const Remote& remote, VelocityLimits limits) {
    const auto pad = decode(remote);
    if (!pad.present) {
        return {false, false, true, {}};
    }
    const float forward = axis(pad.ly);
    return {held(pad.buttons, l2 | up), held(pad.buttons, r2 | a), held(pad.buttons, l2 | b),
            {forward * (forward >= 0 ? limits.forward : limits.backward),
             -limits.lateral * axis(pad.lx), -limits.yaw * axis(pad.rx)}};
}

inline Imu imu_message(const State& state) {
    Imu imu{};
    imu.quaternion() = state.quaternion;
    imu.gyroscope() = state.gyro;
    return imu;
}

inline State from_wire(const LowState& message, const Imu& imu) {
    State state;
    state.quaternion = imu.quaternion();
    state.gyro = imu.gyroscope();
    state.pelvis_quaternion = message.imu_state().quaternion();
    state.pelvis_gyro = message.imu_state().gyroscope();
    for (std::size_t i = 0; i < motor_count; ++i) {
        state.q[i] = message.motor_state()[i].q();
        state.dq[i] = message.motor_state()[i].dq();
    }
    return state;
}

inline LowCmd to_wire(const Command& cmd) {
    LowCmd message{};
    message.mode_pr() = 0;
    message.mode_machine() = mode_machine;
    for (std::size_t i = 0; i < motor_count; ++i) {
        auto& motor = message.motor_cmd()[i];
        motor.mode() = 1;
        motor.q() = cmd.q[i];
        motor.dq() = 0.0f;
        motor.kp() = cmd.kp[i];
        motor.kd() = cmd.kd[i];
        motor.tau() = 0.0f;
    }
    message.crc() = checksum(message);
    return message;
}

inline void wait_tick(Clock::time_point& next, Clock::duration period) {
    next += period;
    if (Clock::now() > next) {
        next = Clock::now();
    }
    std::this_thread::sleep_until(next);
}
}  // namespace g1::dds
