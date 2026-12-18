// Follows the path the arbiter chose, 50 times per second (through mux). Without a fresh
// path to the current goal (planned in the last 2.5 simulated seconds), it drives straight
// at the goal.
#include "link.hpp"
#include "planning.hpp"

#include <optional>

class Controller : public ihrs::core::Node {
public:
    explicit Controller(ihrs::core::NodeHandle node)
        : cmd_(node, "/cmd_vel_auto"),
          odom_(node, "/odom", [this](const Odom& o) { where_ = o; }),
          goal_(node, "/goal", [this](const Goal& g) { target_ = g; }, ihrs::ipc::Start::Latest),
          path_in_(node, "/path", [this](const Path& p) { path_ = p; }) {}

    void on_update(double) override {
        if (!where_ || !target_) {
            return;
        }
        // Planned within the last simulated seconds, for this goal.
        const bool fresh = path_ && path_->waypoint == target_->waypoint &&
                           where_->time - path_->time < kFresh;
        cmd_.publish(fresh ? follow(*path_, *where_) : drive_to(*target_, *where_));
    }

private:
    std::optional<Odom> where_;
    std::optional<Goal> target_;
    static constexpr double kFresh = 2.5; // simulated s; planners replan every 1 s
    std::optional<Path> path_;
    Output<Twist> cmd_;
    Input<Odom> odom_;
    Input<Goal> goal_;
    Input<Path> path_in_;
};

int main() {
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    Controller controller(ctx.create_node("controller"));
    run(exec, controller, 50);
}
