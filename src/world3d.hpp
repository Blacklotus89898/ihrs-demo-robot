#pragma once

// The MuJoCo world of the 3D rover: the model, its data, and the arm and the loose rocks read
// and driven through messages. sim3d steps it; tests step it without messaging.

#include "arm.hpp"
#include "lidar3d.hpp"
#include "messages.hpp"
#include "rover_model.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

/// Roll, pitch, yaw of a MuJoCo quaternion (w, x, y, z).
inline void euler_of(const mjtNum* q, double& roll, double& pitch, double& yaw) {
    roll = std::atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
    pitch = std::asin(std::clamp(2 * (q[0] * q[2] - q[3] * q[1]), -1.0, 1.0));
    yaw = std::atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
}

/// The model, the data and the ids sim3d needs from them.
class World3d {
public:
    explicit World3d(const Ground& ground = default_ground()) : ground_(ground) {
        char error[1000] = "";
        mjSpec* spec = mj_parseXMLString(rover_mjcf(ground_).c_str(), nullptr, error, sizeof error);
        if (spec == nullptr) {
            throw std::runtime_error(error);
        }
        model_ = mj_compile(spec, nullptr);
        const std::string compile_error = mjs_getError(spec);
        mj_deleteSpec(spec);
        if (model_ == nullptr) {
            throw std::runtime_error(compile_error);
        }
        // MuJoCo scales height-field samples by the field's top (size[2]).
        const std::vector<float> samples = ground_.samples();
        if (model_->nhfielddata != static_cast<mjtSize>(samples.size())) {
            mj_deleteModel(model_);
            throw std::runtime_error("height field size differs from the ground's samples");
        }
        const auto top = static_cast<float>(model_->hfield_size[2]);
        for (std::size_t k = 0; k < samples.size(); ++k) {
            model_->hfield_data[k] = samples[k] / top;
        }
        data_ = mj_makeData(model_);
        find_arm();
        mj_forward(model_, data_);
    }

    ~World3d() {
        mj_deleteData(data_);
        mj_deleteModel(model_);
    }
    World3d(const World3d&) = delete;
    World3d& operator=(const World3d&) = delete;

    [[nodiscard]] int id(mjtObj type, const char* name) const {
        const int i = mj_name2id(model_, type, name);
        if (i < 0) {
            throw std::runtime_error(std::string("no ") + name + " in the model");
        }
        return i;
    }

    /// The ground MuJoCo collides with must be the one ground().height() describes. The rays
    /// look at the height field alone: a rock drawn under a probe is not the ground.
    void check_terrain() const {
        const std::pair<double, double> probes[] = {{3.0, -2.0}, {-4.0, 2.5}, {6.0, 5.0}};
        const int ground = id(mjOBJ_GEOM, "ground");
        for (const auto& [x, y] : probes) {
            const mjtNum from[3] = {x, y, 10};
            const mjtNum down[3] = {0, 0, -1};
            const mjtNum d = mj_rayHfield(model_, data_, ground, from, down, nullptr);
            if (d < 0 || std::abs(10 - d - ground_.height(x, y)) > 0.05) {
                throw std::runtime_error("the height field is not where the ground is");
            }
        }
    }

    [[nodiscard]] double time() const { return data_->time; }
    [[nodiscard]] const Ground& ground() const { return ground_; }
    /// One timestep. The arm's controls first move toward their targets, no faster than its
    /// motors turn: a jump in the targets would throw a held rock out of the fingers.
    void step() {
        mjtNum* ctrl = data_->ctrl + arm_actuator_;
        const double dt = model_->opt.timestep;
        for (int k = 0; k < 7; ++k) {
            const double rate = k < 5 ? kArmJointRate : kArmOpeningRate / 2;
            ctrl[k] += std::clamp(arm_target_[k] - ctrl[k], -rate * dt, rate * dt);
        }
        mj_step(model_, data_);
    }

    static constexpr double kArmJointRate = 0.8;   // rad/s
    static constexpr double kArmOpeningRate = 0.1; // m/s

    /// Sets the arm's targets. A joint target that is not finite keeps the last one; the
    /// others are clamped to the arm's limits and the opening to [0, kMaxOpening].
    void apply_arm(const ArmCommand& c) {
        const ArmCommand target = clamp_arm(c);
        for (int k = 0; k < 5; ++k) {
            if (std::isfinite(c.joint[k])) {
                arm_target_[k] = target.joint[k];
            }
        }
        if (std::isfinite(c.opening)) {
            arm_target_[5] = arm_target_[6] = target.opening / 2;
        }
    }

    /// The arm's 7 targets: 5 joints, then each finger's travel (half the opening).
    [[nodiscard]] const double* arm_target() const { return arm_target_; }

    [[nodiscard]] ArmState arm_state() const {
        ArmState s;
        s.time = time();
        for (int k = 0; k < 5; ++k) {
            s.joint[k] = data_->qpos[model_->jnt_qposadr[arm_joint_[k]]];
        }
        s.opening = data_->qpos[model_->jnt_qposadr[finger_[0]]] +
                    data_->qpos[model_->jnt_qposadr[finger_[1]]];
        s.pad[0] = data_->sensordata[pad_[0]];
        s.pad[1] = data_->sensordata[pad_[1]];
        to_rover_frame(data_->site_xpos + 3 * tip_, s.tip);
        return s;
    }

    /// The loose rocks, in the world frame.
    [[nodiscard]] Rocks rocks() const {
        Rocks r;
        r.time = time();
        const auto samples = sample_rocks();
        r.count = static_cast<std::int32_t>(std::min<std::size_t>(samples.size(), kMaxRocks));
        for (int k = 0; k < r.count; ++k) {
            const mjtNum* p = data_->xpos + 3 * rock_body_[static_cast<std::size_t>(k)];
            double local[3];
            to_rover_frame(p, local);
            bool in_bin = true;
            for (int a = 0; a < 3; ++a) {
                in_bin = in_bin && local[a] > kBinMin[a] && local[a] < kBinMax[a];
            }
            r.rock[k] = {k, in_bin ? 1 : 0, static_cast<float>(p[0]), static_cast<float>(p[1]),
                         static_cast<float>(p[2]),
                         static_cast<float>(samples[static_cast<std::size_t>(k)].size)};
        }
        return r;
    }

    /// Puts rock `k`, still, with its centre at `local` in the rover's frame.
    void place_rock(int k, const double (&local)[3]) {
        const int joint = model_->body_jntadr[rock_body_[static_cast<std::size_t>(k)]];
        mjtNum* q = data_->qpos + model_->jnt_qposadr[joint];
        mju_mulMatVec3(q, data_->xmat + 9 * rover_, local);
        for (int a = 0; a < 3; ++a) {
            q[a] += data_->xpos[3 * rover_ + a];
        }
        mjtNum* v = data_->qvel + model_->jnt_dofadr[joint];
        std::fill(v, v + 6, 0.0);
        mj_forward(model_, data_);
    }

    /// Where rock `k`'s centre is, in the rover's frame.
    [[nodiscard]] std::array<double, 3> rock_in_rover_frame(int k) const {
        std::array<double, 3> local{};
        to_rover_frame(data_->xpos + 3 * rock_body_[static_cast<std::size_t>(k)], local.data());
        return local;
    }

    /// The rover's pose: its body's centre and roll, pitch, yaw.
    [[nodiscard]] Pose3d pose3d() const {
        const mjtNum* q = data_->qpos; // the rover's free joint: x y z, then w x y z
        Pose3d p{data_->time, q[0], q[1], q[2], 0, 0, 0};
        euler_of(q + 3, p.roll, p.pitch, p.yaw);
        return p;
    }

    /// What /odom says: x, y, heading, speed ahead and turn rate.
    [[nodiscard]] Odom odom() const {
        const Pose3d p = pose3d();
        const mjtNum* v = data_->qvel; // world linear velocity, then body angular velocity
        mjtNum world_rate[3];
        mju_mulMatVec3(world_rate, data_->xmat + 9 * rover_, v + 3);
        const double speed = v[0] * std::cos(p.yaw) + v[1] * std::sin(p.yaw);
        return {data_->time, p.x, p.y, p.yaw, speed, world_rate[2]};
    }

    /// One turn of the lidar: every ray at once, against the ground and the rocks only. A hit is
    /// a little off (1 cm), as on a real lidar; a miss stays a miss.
    void scan(Points& p, std::mt19937& random) {
        const mjtNum* origin = data_->site_xpos + 3 * lidar_;
        const mjtNum* rotation = data_->site_xmat + 9 * lidar_;
        for (std::size_t k = 0; k < kLidarPoints; ++k) {
            double local[3];
            lidar_ray(static_cast<int>(k) / kLidarBeams, static_cast<int>(k) % kLidarBeams, local);
            mju_mulMatVec3(&directions_[3 * k], rotation, local);
        }
        mj_multiRay(model_, data_, origin, directions_.data(), kWorldOnly, 1, -1, geoms_.data(),
                    distances_.data(), nullptr, kLidarPoints, kLidar3dRange);
        p.time = data_->time;
        p.x = origin[0];
        p.y = origin[1];
        p.z = origin[2];
        p.yaw = std::atan2(rotation[3], rotation[0]);
        std::normal_distribution<double> noise(0.0, 0.01); // m
        for (std::size_t k = 0; k < kLidarPoints; ++k) {
            const double hit = distances_[k] >= 0 && distances_[k] <= kLidar3dRange
                                   ? std::max(0.0, distances_[k] + noise(random))
                                   : -1;
            ray_to_point(origin, &directions_[3 * k], hit, p.px[k], p.py[k], p.pz[k]);
        }
    }

    /// Puts the rover, still, at (x, y) facing `yaw`, just above the ground: for tests.
    void place_rover(double x, double y, double yaw) {
        mjtNum* q = data_->qpos + model_->jnt_qposadr[model_->body_jntadr[rover_]];
        q[0] = x;
        q[1] = y;
        q[2] = ground_.height(x, y) + kRideHeight + 0.03;
        q[3] = std::cos(yaw / 2);
        q[4] = 0;
        q[5] = 0;
        q[6] = std::sin(yaw / 2);
        std::fill(data_->qvel, data_->qvel + model_->nv, 0.0);
        mj_forward(model_, data_);
    }

    /// Ray casts see geom group 0: the ground and the rocks, not the rover.
    static constexpr mjtByte kWorldOnly[mjNGROUP] = {1, 0, 0, 0, 0, 0};

    mjModel* model_ = nullptr;
    mjData* data_ = nullptr;

private:
    /// A world point in the rover's frame.
    void to_rover_frame(const mjtNum* world, double* local) const {
        mjtNum d[3];
        for (int a = 0; a < 3; ++a) {
            d[a] = world[a] - data_->xpos[3 * rover_ + a];
        }
        mju_mulMatTVec3(local, data_->xmat + 9 * rover_, d);
    }

    void find_arm() {
        rover_ = id(mjOBJ_BODY, "rover");
        const char* joints[] = {"waist", "shoulder", "elbow", "wrist_pitch", "wrist_roll"};
        for (int k = 0; k < 5; ++k) {
            arm_joint_[k] = id(mjOBJ_JOINT, joints[k]);
        }
        finger_[0] = id(mjOBJ_JOINT, "finger_l");
        finger_[1] = id(mjOBJ_JOINT, "finger_r");
        pad_[0] = model_->sensor_adr[id(mjOBJ_SENSOR, "pad_l")];
        pad_[1] = model_->sensor_adr[id(mjOBJ_SENSOR, "pad_r")];
        tip_ = id(mjOBJ_SITE, "tip");
        lidar_ = id(mjOBJ_SITE, "lidar");
        arm_actuator_ = id(mjOBJ_ACTUATOR, "arm_waist");
        for (std::size_t k = 0; k < sample_rocks().size(); ++k) {
            rock_body_.push_back(id(mjOBJ_BODY, ("rock" + std::to_string(k)).c_str()));
        }
        apply_arm(arm_stow());
        std::copy(arm_target_, arm_target_ + 7, data_->ctrl + arm_actuator_); // start there
    }

    Ground ground_; // the model is built from it
    int rover_ = 0;
    int arm_joint_[5]{};
    int finger_[2]{};
    long pad_[2]{};
    int tip_ = 0;
    int lidar_ = 0;
    std::vector<mjtNum> directions_ = std::vector<mjtNum>(3 * kLidarPoints);
    std::vector<mjtNum> distances_ = std::vector<mjtNum>(kLidarPoints);
    std::vector<int> geoms_ = std::vector<int>(kLidarPoints);
    int arm_actuator_ = 0;
    double arm_target_[7]{};
    std::vector<int> rock_body_;
};
