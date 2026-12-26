// Follows the path the arbiter chose, 50 times per second (through mux). Without a fresh
// path to the current goal (planned in the last 2.5 simulated seconds), it drives straight
// at the goal. With --3d (the rover on the hills) it waits for a path instead, looks further
// ahead, slows down on slopes and stops at 30 degrees of tilt, before it can tip over.
// Usage: controller [--3d]
#include <ihrs/core/log.hpp>
#include "link.hpp"
#include "planning.hpp"

#include <cstdio>
#include <cstring>
#include <memory>
#include <optional>

class Controller : public ihrs::core::Node {
public:
    Controller(ihrs::core::NodeHandle node, bool hills)
        : hills_(hills), cmd_(node, "/cmd_vel_auto"),
          odom_(node, "/odom", [this](const Odom& o) { where_ = o; }),
          goal_(node, "/goal", [this](const Goal& g) { target_ = g; }, ihrs::ipc::Start::Latest),
          path_in_(node, "/path", [this](const Path& p) { path_ = p; }) {
        if (hills) {
            pose_in_ = std::make_unique<Input<Pose3d>>(node, "/pose3d",
                                                       [this](const Pose3d& p) { pose_ = p; });
        }
    }

    void on_update(double) override {
        if (!where_ || !target_ || (hills_ && !pose_)) {
            return;
        }
        // Planned within the last simulated seconds, for this goal.
        const bool fresh = path_ && path_->waypoint == target_->waypoint &&
                           where_->time - path_->time < kFresh;
        const Twist cmd = autopilot(fresh ? &*path_ : nullptr, *target_, *where_,
                                    hills_ ? &*pose_ : nullptr);
        if (hills_) {
            say(!fresh, waiting_, ihrs::core::log::Level::info, "no path yet, waiting");
            say(slow_down(pose_->roll, pose_->pitch) == 0, tipping_, ihrs::core::log::Level::warn,
                "tilted 30 degrees or more, stopped");
        }
        cmd_.publish(cmd);
    }

private:
    /// Logs the line once each time the condition becomes true.
    static void say(bool now, bool& before, ihrs::core::log::Level level, const char* line) {
        if (now && !before) {
            level == ihrs::core::log::Level::warn ? ihrs::core::log::warn("%s", line)
                                                  : ihrs::core::log::info("%s", line);
        }
        before = now;
    }

    bool hills_;
    bool waiting_ = false;
    bool tipping_ = false;
    std::optional<Pose3d> pose_;
    std::optional<Odom> where_;
    std::optional<Goal> target_;
    static constexpr double kFresh = 2.5; // simulated s; planners replan every 1 s
    std::optional<Path> path_;
    Output<Twist> cmd_;
    Input<Odom> odom_;
    Input<Goal> goal_;
    Input<Path> path_in_;
    std::unique_ptr<Input<Pose3d>> pose_in_;
};

int main(int argc, char** argv) {
    const bool hills = argc == 2 && std::strcmp(argv[1], "--3d") == 0;
    if (argc > 2 || (argc == 2 && !hills)) {
        std::cerr << "usage: controller [--3d]\n";
        return 2;
    }
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    Controller controller(ctx.create_node("controller"), hills);
    run(exec, controller, 50);
}
