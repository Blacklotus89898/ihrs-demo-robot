// The rover on hills, simulated by MuJoCo. Takes the same speed commands as `sim` and publishes
// the same /odom, /imu and /clock, so the 2D programs work with it, plus what only a 3D rover
// has: its 3D pose, a 6-axis IMU, a 3D lidar and the true height map. Its arm follows /arm_cmd
// and reports /arm_state; /rocks_true says where the loose rocks are.
//
// Steps of 5 ms of simulated time, as fast as /sim_speed asks: 1 is real time, 0 paused.
//
// Usage: sim3d [--seed N] [--view [picture.bmp]] [--dump-model <base>]
//   --seed N   drives on the world of seed N (default 0, the demo's world; see make_ground)
//   --view     opens a 3D window that follows the rover, and saves its last frame to the picture
//              when it ends
//   --dump-model writes the world's model to <base>.mjb (MuJoCo's binary format, heights
//              included) and its true heights to <base>.heights (160 x 160 float32, as on
//              /elevation_true), the planners' costs on them to <base>.cost (uint8, as on
//              /terrain with --source truth) and the controls it starts with to <base>.ctrl
//              (float64, the arm stowed), then exits: for training a driver outside the stack
#include <ihrs/core/log.hpp>
#include "lidar3d.hpp"
#include "link.hpp"
#include "terrain_mapping.hpp"
#include "world3d.hpp"
#ifdef SIM3D_VIEW
#include "view3d.hpp"
#endif

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <memory>
#include <numbers>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

/// Writes the world's model, true heights, the planners' costs on them and the starting
/// controls (the arm stowed) for `--dump-model`; false if a file cannot be written.
bool dump_model(const Ground& ground, const std::string& base) {
    const std::string heights = base + ".heights";
    const std::string model = base + ".mjb";
    const std::unique_ptr<Elevation> e = true_elevation(ground);
    const auto cells = static_cast<std::size_t>(e->width * e->height);
    std::FILE* f = std::fopen(heights.c_str(), "wb");
    const bool written = f != nullptr && std::fwrite(e->h, sizeof(float), cells, f) == cells;
    if (f == nullptr || std::fclose(f) != 0 || !written) {
        ihrs::core::log::error("cannot write %s", heights.c_str());
        return false;
    }
    const std::string costs = base + ".cost";
    const auto terrain = std::make_unique<TerrainMap>(to_terrain(*e));
    std::FILE* t = std::fopen(costs.c_str(), "wb");
    const bool mapped = t != nullptr && std::fwrite(terrain->cost, 1, cells, t) == cells;
    if (t == nullptr || std::fclose(t) != 0 || !mapped) {
        ihrs::core::log::error("cannot write %s", costs.c_str());
        return false;
    }
    const World3d world(ground);
    std::remove(model.c_str()); // an old file must not pass for a new one
    mj_saveModel(world.model_, model.c_str(), nullptr, 0);
    std::FILE* check = std::fopen(model.c_str(), "rb");
    if (check == nullptr) {
        ihrs::core::log::error("cannot write %s", model.c_str());
        return false;
    }
    std::fclose(check);
    const std::string controls = base + ".ctrl";
    const auto nu = static_cast<std::size_t>(world.model_->nu);
    std::FILE* c = std::fopen(controls.c_str(), "wb");
    const bool all = c != nullptr && std::fwrite(world.data_->ctrl, sizeof(mjtNum), nu, c) == nu;
    if (c == nullptr || std::fclose(c) != 0 || !all) {
        ihrs::core::log::error("cannot write %s", controls.c_str());
        return false;
    }
    return true;
}

/// A seed: digits only, within unsigned.
bool parse_seed(const char* text, unsigned& seed) {
    if (std::isdigit(static_cast<unsigned char>(text[0])) == 0) {
        return false;
    }
    char* end = nullptr;
    errno = 0;
    const unsigned long n = std::strtoul(text, &end, 10);
    if (*end != '\0' || errno != 0 || n > std::numeric_limits<unsigned>::max()) {
        return false;
    }
    seed = static_cast<unsigned>(n);
    return true;
}

} // namespace

class Sim3d : public ihrs::core::Node {
public:
    Sim3d(ihrs::core::NodeHandle node, const Ground& ground)
        : world_(ground), rover_(world_.id(mjOBJ_BODY, "rover")),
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

    static constexpr double kMaxSpeed = 16.0;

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
            speed == 0 ? ihrs::core::log::info("paused")
                       : ihrs::core::log::info("speed x%g", speed);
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
        pose_.publish(world_.pose3d());
        odom_.publish(world_.odom());

        const mjtNum* accel = d->sensordata + accel_;
        const mjtNum* gyro = d->sensordata + gyro_;
        imu_.publish({time(), accel[0], gyro[2]});
        imu3d_.publish({time(), {accel[0], accel[1], accel[2]}, {gyro[0], gyro[1], gyro[2]}});
    }

    /// One turn of the lidar.
    void scan() {
        world_.scan(*points_, random_);
        points_out_.publish(*points_);
    }

    World3d world_;
    int rover_;
    long accel_;
    long gyro_;
    std::unique_ptr<Elevation> elevation_ = true_elevation(world_.ground());
    std::unique_ptr<Points> points_ = std::make_unique<Points>();
    std::mt19937 random_{42};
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
    bool view = false;
    std::string picture;
    unsigned seed = 0;
    std::string dump;
    for (int k = 1; k < argc; ++k) {
        const std::string arg = argv[k];
        if (arg == "--view") {
            view = true;
            if (k + 1 < argc && argv[k + 1][0] != '-') {
                picture = argv[++k];
            }
        } else if (arg == "--seed" && k + 1 < argc && parse_seed(argv[k + 1], seed)) {
            ++k;
        } else if (arg == "--dump-model" && k + 1 < argc && argv[k + 1][0] != '-') {
            dump = argv[++k];
        } else {
            std::fprintf(stderr, "usage: sim3d [--seed N] [--view [picture.bmp]] "
                                 "[--dump-model <base>]\n");
            return 2;
        }
    }
    try {
        if (!dump.empty()) {
            return dump_model(make_ground(seed), dump) ? 0 : 1;
        }
        ihrs::core::Context ctx;
        ihrs::core::Executor exec(ctx);
        Sim3d sim(ctx.create_node("sim3d"), make_ground(seed));
        if (view) {
#ifdef SIM3D_VIEW
            sim.open_view();
#else
            ihrs::core::log::error("built without SDL2, so without --view");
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
        ihrs::core::log::error("%s", e.what());
        return 1;
    }
}
