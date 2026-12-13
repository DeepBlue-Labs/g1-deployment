#pragma once

#include "inference/policy.h"

#include <mujoco/mujoco.h>

namespace g1 {
class Simulation {
public:
    Simulation(const std::filesystem::path& scene, const JointConfig& joints, PolicyKind kind,
               bool tracking = false);
    State state() const;
    void reset();
    void reset_supine();
    State torso_state() const;
    static constexpr double push_impulse = 10.0;  // N s
    void push(double angle);
    void step(const Command& cmd);
    double time() const { return data_->time; }
    double timestep() const { return model_->opt.timestep; }
    int substeps() const { return substeps_; }
    std::array<double, 3> position() const;
    const mjModel* model() const { return model_.get(); }
    void update_scene(const mjvOption& options, mjvCamera& camera, mjvScene& scene) const;

private:
    struct Index { int q, dq, actuator; };
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
    std::array<Index, motor_count> index_{};
    std::array<MotorCurve, motor_count> curves_{};
    int key_ = -1, gyro_ = -1, imu_ = -1, pelvis_ = -1, root_qpos_ = -1;
    int pelvis_gyro_ = -1, pelvis_imu_ = -1;
    int torso_imu_ = -1, torso_gyro_ = -1;
    int substeps_ = 0;
    std::array<double, 2> push_direction_{};
    double arrow_until_ = 0;
};
}  // namespace g1
