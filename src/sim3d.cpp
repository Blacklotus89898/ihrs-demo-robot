// The rover on hills, simulated by MuJoCo. Takes the same speed commands as `sim` and publishes
// the same /odom, /imu and /clock, so the 2D programs work with it, plus what only a 3D rover
// has: its 3D pose, a 6-axis IMU, a 3D lidar and the true height map. Its arm follows /arm_cmd
// and reports /arm_state; /rocks_true says where the loose rocks are.
//
// Steps of 5 ms of simulated time, as fast as /sim_speed asks: 1 is real time, 0 paused.
//
// Usage: sim3d [--view [picture.bmp]]   --view opens a 3D window that follows the rover, and
//                                        saves its last frame to the picture when it ends
#include "lidar3d.hpp"
#include "link.hpp"
#include "world3d.hpp"
#ifdef SIM3D_VIEW
#include "view3d.hpp"
#endif

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <numbers>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

/// The true height map, at the centres of the published cells.
std::unique_ptr<Elevation> true_elevation() {
    auto e = std::make_unique<Elevation>();
    for (int j = 0; j < e->height; ++j) {
        for (int i = 0; i < e->width; ++i) {
            e->h[j * e->width + i] =
                static_cast<float>(world_height(e->origin_x + (i + 0.5) * e->resolution,
                                                e->origin_y + (j + 0.5) * e->resolution));
        }
    }
    return e;
}

} // namespace

class Sim3d : public ihrs::core::Node {
public:
    explicit Sim3d(ihrs::core::NodeHandle node)
        : rover_(world_.id(mjOBJ_BODY, "rover")), lidar_(world_.id(mjOBJ_SITE, "lidar")),
          accel_(world_.model_->sensor_adr[world_.id(mjOBJ_SENSOR, "accel")]),
          gyro_(world_.model_->sensor_adr[world_.id(mjOBJ_SENSOR, "gyro")]), odom_(node, "/odom"),
          imu_(node, "/imu"), clock_(node, "/clock"), pose_(node, "/pose3d"),
          imu3d_(node, "/imu3d"), points_out_(node, "/points"),
          elevation_out_(node, "/elevation_true"),
          cmd_(node, "/cmd_vel",
               [this](const Twist& c) {
                   command_ = c;
                   command_time_ = time();
               }),
          speed_in_(node, "/sim_speed", [this](const SimSpeed& s) { set_speed(s.speed); },
                    ihrs::ipc::Start::Latest),
          arm_out_(node, "/arm_state"), rocks_out_(node, "/rocks_true"),
          arm_in_(node, "/arm_cmd", [this](const ArmCommand& c) { world_.apply_arm(c); }) {
        world_.check_terrain();
        publish_state();
        elevation_out_.publish(*elevation_);
        arm_out_.publish(world_.arm_state()); // teleop can start from it even when paused
        rocks_out_.publish(world_.rocks());
    }

    /// Called 200 times per real second: as many 5 ms steps as the speed asks for.
    void on_update(double dt) override {
        target_ += dt * speed_;
        while (time() + kStep / 2 < target_) {
            advance();
        }
        clock_.publish({time(), speed_});
#ifdef SIM3D_VIEW
        if (view_ != nullptr && ++updates_ % 7 == 0) {
            draw();
        }
#endif
    }

    static constexpr double kMaxSpeed = 4.0;

#ifdef SIM3D_VIEW
    /// Opens the 3D window; it is drawn about 30 times per real second.
    void open_view() { view_ = std::make_unique<View3d>(world_.model_, rover_); }
    void save_view(const std::string& path) {
        if (view_ != nullptr) {
            view_->save(path);
        }
    }
#endif

private:
    static constexpr double kStep = 0.005;         // s, the model's timestep
    static constexpr double kCommandTimeout = 0.3; // simulated s
    static constexpr long kStepsPerScan = 20;      // 10 Hz
    static constexpr long kStepsPerMap = 200;      // 1 Hz
    static constexpr long kStepsPerArm = 4;        // 50 Hz
    static constexpr long kStepsPerRocks = 100;    // 2 Hz

    [[nodiscard]] double time() const { return world_.data_->time; }

    void set_speed(double speed) {
        speed = std::clamp(speed, 0.0, kMaxSpeed); // NaN is not a speed: keep the old one
        if (speed == speed && speed != speed_) {
            speed == 0 ? std::printf("sim3d: paused\n")
                       : std::printf("sim3d: speed x%g\n", speed);
            std::fflush(stdout);
            speed_ = speed;
            target_ = time(); // no catching up after a pause
        }
    }

    void advance() {
        if (time() - command_time_ > kCommandTimeout) {
            command_ = {}; // the controller is gone: stop
        }
        const double left = (command_.speed - command_.turn_rate * kTrack / 2) / kWheelRadius;
        const double right = (command_.speed + command_.turn_rate * kTrack / 2) / kWheelRadius;
        mjtNum* ctrl = world_.data_->ctrl; // fl, fr, rl, rr
        ctrl[0] = ctrl[2] = std::clamp(left, -kMaxWheelSpeed3d, kMaxWheelSpeed3d);
        ctrl[1] = ctrl[3] = std::clamp(right, -kMaxWheelSpeed3d, kMaxWheelSpeed3d);
        world_.step();
        ++steps_;
        publish_state();
        if (steps_ % kStepsPerScan == 0) {
            scan();
        }
        if (steps_ % kStepsPerArm == 0) {
            arm_out_.publish(world_.arm_state());
        }
        if (steps_ % kStepsPerRocks == 0) {
            rocks_out_.publish(world_.rocks());
        }
        if (steps_ % kStepsPerMap == 0) {
            elevation_->time = time();
            elevation_out_.publish(*elevation_);
        }
    }

#ifdef SIM3D_VIEW
    void draw() {
        const mjtNum* q = world_.data_->qpos;
        double roll = 0;
        double pitch = 0;
        double yaw = 0;
        euler_of(q + 3, roll, pitch, yaw);
        char speed[16] = "PAUSED";
        if (speed_ != 0) {
            std::snprintf(speed, sizeof speed, "x%g", speed_);
        }
        char text[160];
        std::snprintf(text, sizeof text, "t %.1f s  %s  roll %.0f  pitch %.0f deg", time(), speed,
                      roll * 180 / std::numbers::pi, pitch * 180 / std::numbers::pi);
        if (!view_->frame(world_.data_, text)) {
            g_executor->stop(); // the window was closed
        }
    }
#endif

    void publish_state() {
        const mjData* d = world_.data_;
        const mjtNum* q = d->qpos; // free joint: x y z, then quaternion w x y z
        Pose3d p{time(), q[0], q[1], q[2], 0, 0, 0};
        euler_of(q + 3, p.roll, p.pitch, p.yaw);
        pose_.publish(p);

        const mjtNum* v = d->qvel; // free joint: world linear velocity, then body angular one
        mjtNum world_rate[3];
        mju_mulMatVec3(world_rate, d->xmat + 9 * rover_, v + 3);
        const double speed = v[0] * std::cos(p.yaw) + v[1] * std::sin(p.yaw);
        odom_.publish({time(), p.x, p.y, p.yaw, speed, world_rate[2]});

        const mjtNum* accel = d->sensordata + accel_;
        const mjtNum* gyro = d->sensordata + gyro_;
        imu_.publish({time(), accel[0], gyro[2]});
        imu3d_.publish({time(), {accel[0], accel[1], accel[2]}, {gyro[0], gyro[1], gyro[2]}});
    }

    /// One turn of the lidar: every ray at once, against the ground and the rocks only.
    void scan() {
        const mjtNum* origin = world_.data_->site_xpos + 3 * lidar_;
        const mjtNum* rotation = world_.data_->site_xmat + 9 * lidar_;
        for (std::size_t k = 0; k < kLidarPoints; ++k) {
            double local[3];
            lidar_ray(static_cast<int>(k) / kLidarBeams, static_cast<int>(k) % kLidarBeams, local);
            mju_mulMatVec3(&directions_[3 * k], rotation, local);
        }
        mj_multiRay(world_.model_, world_.data_, origin, directions_.data(), World3d::kWorldOnly, 1,
                    -1, geoms_.data(), distances_.data(), nullptr, kLidarPoints, kLidar3dRange);
        Points& p = *points_;
        p.time = time();
        p.x = origin[0];
        p.y = origin[1];
        p.z = origin[2];
        p.yaw = std::atan2(rotation[3], rotation[0]);
        for (std::size_t k = 0; k < kLidarPoints; ++k) {
            // A hit is a little off, as on a real lidar; a miss stays a miss.
            const double hit = distances_[k] >= 0 && distances_[k] <= kLidar3dRange
                                   ? std::max(0.0, distances_[k] + range_noise_(random_))
                                   : -1;
            ray_to_point(origin, &directions_[3 * k], hit, p.px[k], p.py[k], p.pz[k]);
        }
        points_out_.publish(p);
    }

    World3d world_;
    int rover_;
    int lidar_;
    long accel_;
    long gyro_;
    std::unique_ptr<Elevation> elevation_ = true_elevation();
    std::unique_ptr<Points> points_ = std::make_unique<Points>();
    std::vector<mjtNum> directions_ = std::vector<mjtNum>(3 * kLidarPoints);
    std::vector<mjtNum> distances_ = std::vector<mjtNum>(kLidarPoints);
    std::vector<int> geoms_ = std::vector<int>(kLidarPoints);
    std::mt19937 random_{42};
    std::normal_distribution<double> range_noise_{0.0, 0.01}; // m
    long steps_ = 0;
    double speed_ = 1.0;
    double target_ = 0.0; // simulated time to reach
    Twist command_;
    double command_time_ = -1;
    Output<Odom> odom_;
    Output<Imu> imu_;
    Output<SimClock> clock_;
    Output<Pose3d> pose_;
    Output<Imu3d> imu3d_;
    Output<Points> points_out_;
    Output<Elevation> elevation_out_;
    Input<Twist> cmd_;
    Input<SimSpeed> speed_in_;
    Output<ArmState> arm_out_;
    Output<Rocks> rocks_out_;
    Input<ArmCommand> arm_in_;
#ifdef SIM3D_VIEW
    std::unique_ptr<View3d> view_;
    long updates_ = 0;
#endif
};

int main(int argc, char** argv) {
    const bool view = argc > 1 && std::string(argv[1]) == "--view";
    const std::string picture = view && argc > 2 ? argv[2] : "";
    if (argc > 1 && !view) {
        std::fprintf(stderr, "usage: sim3d [--view [picture.bmp]]\n");
        return 2;
    }
    try {
        ihrs::core::Context ctx;
        ihrs::core::Executor exec(ctx);
        Sim3d sim(ctx.create_node("sim3d"));
        if (view) {
#ifdef SIM3D_VIEW
            sim.open_view();
#else
            std::fprintf(stderr, "sim3d: built without SDL2, so without --view\n");
            return 2;
#endif
        }
        run(exec, sim, 200);
#ifdef SIM3D_VIEW
        if (!picture.empty()) {
            sim.save_view(picture);
        }
#endif
    } catch (const std::exception& e) {
        std::fprintf(stderr, "sim3d: %s\n", e.what());
        return 1;
    }
}
