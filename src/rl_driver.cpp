// The learned driver: drives the rover along the arbiter's path with the network trained in
// training/ (policies/rough_ground.txt), in place of `controller --3d`. 20 times per second, as
// in training, it builds the observation (src/rl_observation.hpp) from what the rover senses and
// the map's heights, and sends the network's speed and turn rate on /cmd_vel_auto. It holds
// still exactly when the controller would (hold_still: no fresh path, at the goal, 30 degrees).
// Usage: rl_driver [--policy file]
#include <ihrs/core/log.hpp>
#include "link.hpp"
#include "mlp.hpp"
#include "planning.hpp"
#include "rl_observation.hpp"

#include <cstring>
#include <iostream>
#include <memory>
#include <optional>
#include <string>

namespace {

// The action [-1, 1] spans these, as in training/rover_env.py (SPEED, TURN).
constexpr double kSlowest = -0.3, kFastest = 0.8; // m/s
constexpr double kMaxTurn = 3.0;                  // rad/s
constexpr double kTrainedSpacing = 0.1;           // m between path points (make_path)

double lerp(float a, double lo, double hi) { return lo + (a + 1.0) * (hi - lo) / 2; }

} // namespace

class RlDriver : public ihrs::core::Node {
public:
    RlDriver(ihrs::core::NodeHandle node, Mlp mlp)
        : mlp_(std::move(mlp)), cmd_(node, "/cmd_vel_auto"),
          odom_(node, "/odom", [this](const Odom& o) { where_ = o; }),
          goal_(node, "/goal", [this](const Goal& g) { target_ = g; }, ihrs::ipc::Start::Latest),
          path_in_(node, "/path", [this](const Path& p) { path_ = p; }),
          pose_in_(node, "/pose3d", [this](const Pose3d& p) { pose_ = p; }),
          imu_in_(node, "/imu3d", [this](const Imu3d& i) { imu_ = i; }),
          terrain_in_(node, "/terrain", [this](const TerrainMap& t) {
              if (!terrain_) {
                  terrain_ = std::make_unique<TerrainMap>();
              }
              *terrain_ = t;
          }) {}

    void on_update(double) override {
        if (!where_ || !target_ || !pose_) {
            return;
        }
        const bool fresh = path_ && path_->waypoint == target_->waypoint &&
                           where_->time - path_->time < kFreshPath;
        const bool senses = imu_ && terrain_;
        Twist cmd{0, 0};
        if (senses && !hold_still(fresh ? &*path_ : nullptr, *target_, *where_, *pose_)) {
            // Points 0.1 m apart, as in training: the planners' can be metres apart.
            const Path path = densify(*path_, kTrainedSpacing);
            const auto action =
                mlp_.act(rl_observation(*pose_, *imu_, *where_, path, grid_of(*terrain_)));
            cmd = {lerp(action[0], kSlowest, kFastest), lerp(action[1], -kMaxTurn, kMaxTurn)};
        }
        say(!fresh || !senses, waiting_, "no path, imu or terrain yet, waiting");
        cmd_.publish(cmd);
    }

private:
    static void say(bool now, bool& before, const char* line) {
        if (now && !before) {
            ihrs::core::log::info("%s", line);
        }
        before = now;
    }

    Mlp mlp_;
    bool waiting_ = false;
    std::optional<Odom> where_;
    std::optional<Goal> target_;
    std::optional<Path> path_;
    std::optional<Pose3d> pose_;
    std::optional<Imu3d> imu_;
    std::unique_ptr<TerrainMap> terrain_; // large: on the heap
    Output<Twist> cmd_;
    Input<Odom> odom_;
    Input<Goal> goal_;
    Input<Path> path_in_;
    Input<Pose3d> pose_in_;
    Input<Imu3d> imu_in_;
    Input<TerrainMap> terrain_in_;
};

int main(int argc, char** argv) {
    std::string policy = std::string(DEMO_DIR) + "/policies/rough_ground.txt";
    if (argc == 3 && std::strcmp(argv[1], "--policy") == 0) {
        policy = argv[2];
    } else if (argc != 1) {
        std::cerr << "usage: rl_driver [--policy file]\n";
        return 2;
    }
    std::string error;
    auto mlp = Mlp::load(policy, error);
    if (!mlp) {
        std::cerr << "rl_driver: " << error << "\n";
        return 1;
    }
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    RlDriver driver(ctx.create_node("rl_driver"), std::move(*mlp));
    run(exec, driver, 20);
}
