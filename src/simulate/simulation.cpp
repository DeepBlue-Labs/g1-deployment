#include "simulate/simulation.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace g1 {
namespace {
int named(const mjModel* model, mjtObj type, const char* name) {
    const int id = mj_name2id(model, type, name);
    if (id < 0) {
        throw std::runtime_error(std::string("missing MuJoCo object: ") + name);
    }
    return id;
}
}  // namespace

Simulation::Simulation(const std::filesystem::path& scene, const JointConfig& joints, PolicyKind kind,
                       bool tracking) {
    char error[1024]{};
    model_.reset(mj_loadXML(scene.c_str(), nullptr, error, sizeof(error)));
    if (!model_) {
        throw std::runtime_error(error);
    }
    const bool tienkung = uses_tienkung_control(kind);
    const bool amp = kind == PolicyKind::amp_guard;
    substeps_ = tienkung || amp || tracking ? 4 : 3;
    if (tracking) {
        model_->opt.timestep = policy_ms / 1000.0 / substeps_;
    }
    if (model_->nu != motor_count ||
        std::abs(model_->opt.timestep * substeps_ - policy_ms / 1000.0) > 1e-9) {
        throw std::runtime_error("unexpected MuJoCo model size or timestep");
    }
    key_ = named(model_.get(), mjOBJ_KEY, "guard");
    const char* gyro = tienkung ? "imu-pelvis-angular-velocity" : amp ? "pelvis_gyro" : "torso_gyro";
    gyro_ = model_->sensor_adr[named(model_.get(), mjOBJ_SENSOR, gyro)];
    imu_ = named(model_.get(), mjOBJ_SITE, uses_pelvis_imu(kind) ? "imu_in_pelvis" : "imu_in_torso");
    pelvis_imu_ = named(model_.get(), mjOBJ_SITE, "imu_in_pelvis");
    pelvis_gyro_ = model_->sensor_adr[named(model_.get(), mjOBJ_SENSOR,
                                           tienkung ? gyro : "pelvis_gyro")];
    torso_imu_ = mj_name2id(model_.get(), mjOBJ_SITE, "imu_in_torso");
    torso_gyro_ = mj_name2id(model_.get(), mjOBJ_SENSOR, tienkung ? "imu-torso-angular-velocity" : "torso_gyro");
    pelvis_ = named(model_.get(), mjOBJ_BODY, "pelvis");
    if (tienkung) {
        const int joint = model_->body_jntadr[pelvis_];
        if (joint < 0 || model_->jnt_type[joint] != mjJNT_FREE) {
            throw std::runtime_error("TienKung v9 requires a free pelvis joint");
        }
        root_qpos_ = model_->jnt_qposadr[joint];
    }
    for (std::size_t i = 0; i < motor_count; ++i) {
        const auto& joint = joints[i];
        const int j = named(model_.get(), mjOBJ_JOINT, joint.name.c_str());
        const int a = named(model_.get(), mjOBJ_ACTUATOR, joint.name.c_str());
        index_[i] = {model_->jnt_qposadr[j], model_->jnt_dofadr[j], a};
        if (amp) curves_[i] = joint.curve;
        if (tienkung || amp) {
            const int dof = index_[i].dq;
            model_->dof_damping[dof] = 0;
            model_->dof_frictionloss[dof] = 0;
            model_->dof_armature[dof] = joint.armature;
            model_->actuator_biastype[a] = mjBIAS_AFFINE;
            model_->actuator_ctrllimited[a] = false;
            model_->actuator_forcelimited[a] = true;
            model_->actuator_forcerange[2*a] = -joint.effort;
            model_->actuator_forcerange[2*a + 1] = joint.effort;
        }
        if (model_->actuator_trnid[2*a] != j ||
            std::abs(model_->actuator_forcerange[2*a + 1] - joint.effort) > 1e-6) {
            throw std::runtime_error("simulation actuator mismatch: " + joint.name);
        }
    }
    if (tienkung) {
        for (int g = 0; g < model_->ngeom; ++g) {
            if (model_->geom_contype[g] == 0 && model_->geom_conaffinity[g] == 0) continue;
            const bool ground = model_->geom_bodyid[g] == 0;
            model_->geom_contype[g] = ground ? 1 : 2;
            model_->geom_conaffinity[g] = ground ? 2 : 1;
            model_->geom_friction[3*g] = 0.725;
        }
        std::fill_n(model_->sensor_noise, model_->nsensor, 0);
    }
    if (amp) {
        // UniLab AMP uses the sole capsules without the auxiliary corner spheres.
        for (int g = 0; g < model_->ngeom; ++g) {
            const char* name = mj_id2name(model_.get(), mjOBJ_GEOM, g);
            if (!name) continue;
            const std::string_view geom(name);
            if (geom.find("_foot_contact_") != geom.npos) {
                model_->geom_contype[g] = model_->geom_conaffinity[g] = 0;
            } else if (geom.find("_collision") != geom.npos) {
                const bool foot = geom.find("_foot") != geom.npos;
                model_->geom_condim[g] = foot ? 3 : 1;
                if (foot) model_->geom_priority[g] = 1;
            }
        }
    }
    data_.reset(mj_makeData(model_.get()));
    if (!data_) {
        throw std::runtime_error("could not allocate MuJoCo data");
    }
    reset();
    for (std::size_t i = 0; i < motor_count; ++i) {
        if (std::abs(data_->qpos[index_[i].q] - joints[i].home) > 1e-6) {
            throw std::runtime_error("guard keyframe mismatch: " + joints[i].name);
        }
    }
}

void Simulation::reset() {
    mj_resetDataKeyframe(model_.get(), data_.get(), key_);
    arrow_until_ = 0;
    if (root_qpos_ < 0) {
        std::fill_n(data_->ctrl, model_->nu, 0);
    }
    mj_forward(model_.get(), data_.get());
}

void Simulation::reset_supine() {
    reset();
    // Rotate the free base onto its back, then let contacts settle under gravity.
    const int root = model_->jnt_qposadr[model_->body_jntadr[pelvis_]];
    auto* base = data_->qpos + root;
    base[2] = 0.155;
    base[3] = std::sqrt(0.5);
    base[4] = base[6] = 0;
    base[5] = -base[3];
    for (const auto& index : index_) data_->qpos[index.q] = 0;
    data_->qpos[index_[16].q] = 0.24;
    data_->qpos[index_[23].q] = -0.24;
    // At zero elbow angle the forearms point up. Let both wrists settle on the floor.
    data_->qpos[index_[18].q] = data_->qpos[index_[25].q] = 1.40;
    // Mirror wrist roll so both palms face the ground.
    data_->qpos[index_[19].q] = mjPI / 2;
    data_->qpos[index_[26].q] = -mjPI / 2;
    mj_forward(model_.get(), data_.get());
    Command settle{};
    settle.kd.fill(3.0f);
    for (int i = 0; i < 600 / policy_ms * substeps_; ++i) step(settle);
    data_->time = 0;
}

State Simulation::torso_state() const {
    if (torso_imu_ < 0 || torso_gyro_ < 0) throw std::runtime_error("SAC proxy requires torso IMU");
    auto out = state();
    mjtNum quat[4];
    mju_mat2Quat(quat, data_->site_xmat + 9 * torso_imu_);
    std::copy_n(quat, 4, out.quaternion.begin());
    std::copy_n(data_->sensordata + model_->sensor_adr[torso_gyro_], 3, out.gyro.begin());
    return out;
}

void Simulation::update_scene(const mjvOption& options, mjvCamera& camera, mjvScene& scene) const {
    mjv_updateScene(model_.get(), data_.get(), &options, nullptr, &camera, mjCAT_ALL, &scene);
    if (time() < arrow_until_ && scene.ngeom < scene.maxgeom) {
        const auto* from = data_->xipos + 3 * pelvis_;
        const mjtNum to[3]{from[0] + 0.65 * push_direction_[0], from[1] + 0.65 * push_direction_[1], from[2]};
        const float orange[4]{1.0f, 0.35f, 0.02f, 1.0f};
        auto& arrow = scene.geoms[scene.ngeom++];
        mjv_initGeom(&arrow, mjGEOM_ARROW, nullptr, nullptr, nullptr, orange);
        mjv_connector(&arrow, mjGEOM_ARROW, 0.025, from, to);
    }
}

State Simulation::state() const {
    State result;
    mjtNum quat[4];
    if (root_qpos_ >= 0) {
        std::copy_n(data_->qpos + root_qpos_ + 3, 4, quat);
    } else {
        mju_mat2Quat(quat, data_->site_xmat + 9 * imu_);
    }
    for (std::size_t i = 0; i < result.quaternion.size(); ++i) {
        result.quaternion[i] = static_cast<float>(quat[i]);
    }
    for (std::size_t i = 0; i < result.gyro.size(); ++i) {
        result.gyro[i] = static_cast<float>(data_->sensordata[gyro_ + i]);
        result.pelvis_gyro[i] = static_cast<float>(data_->sensordata[pelvis_gyro_ + i]);
    }
    if (root_qpos_ < 0) {
        mju_mat2Quat(quat, data_->site_xmat + 9 * pelvis_imu_);
    }
    for (std::size_t i = 0; i < result.pelvis_quaternion.size(); ++i) {
        result.pelvis_quaternion[i] = static_cast<float>(quat[i]);
    }
    for (std::size_t i = 0; i < motor_count; ++i) {
        result.q[i] = static_cast<float>(data_->qpos[index_[i].q]);
        result.dq[i] = static_cast<float>(data_->qvel[index_[i].dq]);
    }
    return result;
}

void Simulation::push(double angle) {
    // MuJoCo takes a world-frame force at the body COM. Keep impulse independent of dt.
    push_direction_ = {std::cos(angle), std::sin(angle)};
    auto* force = data_->xfrc_applied + 6 * pelvis_;
    for (int i = 0; i < 2; ++i) force[i] += push_impulse * push_direction_[i] / timestep();
    arrow_until_ = time() + 0.45;
}

void Simulation::step(const Command& cmd) {
    for (std::size_t i = 0; i < motor_count; ++i) {
        const int a = index_[i].actuator;
        // Apply DDS PD through MuJoCo's position actuator so implicit damping
        // and the per-actuator force limits match the training scene.
        model_->actuator_gainprm[a*mjNGAIN] = cmd.kp[i];
        model_->actuator_biasprm[a*mjNBIAS + 1] = -cmd.kp[i];
        model_->actuator_biasprm[a*mjNBIAS + 2] = -cmd.kd[i];
        data_->ctrl[a] = cmd.q[i];
        const auto& curve = curves_[i];
        if (curve.no_load_speed > 0 && cmd.kp[i] > 0) {
            // Reproduce UniLab motor_effort at every physics substep, keeping implicit PD.
            const double pos = data_->qpos[index_[i].q], vel = data_->qvel[index_[i].dq];
            const double desired = cmd.kp[i] * (cmd.q[i] - pos) - cmd.kd[i] * vel;
            const double peak = vel * desired > 0 ? curve.drive : curve.brake;
            const double limit = peak * std::clamp((curve.no_load_speed - std::abs(vel)) /
                                                   (curve.no_load_speed - curve.knee_speed), 0., 1.);
            const double effort = std::clamp(desired, -limit, limit)
                                - curve.dry * std::tanh(vel / 0.01) - curve.viscous * vel;
            data_->ctrl[a] = pos + (effort + cmd.kd[i] * vel) / cmd.kp[i];
        }
    }
    mj_step(model_.get(), data_.get());
    // The arrow remains visible, but the push lasts just one physics step.
    std::fill_n(data_->xfrc_applied + 6 * pelvis_, 2, 0.0);
    // v9 samples the gyro left by mj_step and the integrated free-joint quaternion.
    if (root_qpos_ < 0) {
        mj_forward(model_.get(), data_.get());
    }
}

std::array<double, 3> Simulation::position() const {
    const auto* position = root_qpos_ >= 0 ? data_->qpos + root_qpos_ : data_->xpos + 3 * pelvis_;
    return {position[0], position[1], position[2]};
}
}  // namespace g1
