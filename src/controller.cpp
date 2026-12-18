// Follows the path the arbiter chose, 50 times per second (through mux). Without a fresh
// path to the current goal, it drives straight at the goal.
#include "link.hpp"
#include "planning.hpp"

#include <chrono>
#include <optional>

class Controller : public ihrs::core::Node {
public:
    explicit Controller(ihrs::core::NodeHandle node)
        : cmd_(node, "/cmd_vel_auto"),
          odom_(node, "/odom", [this](const Odom& o) { where_ = o; }),
          goal_(node, "/goal", [this](const Goal& g) { target_ = g; }, ihrs::ipc::Start::Latest),
          path_in_(node, "/path", [this](const Path& p) {
              path_ = p;
              path_at_ = std::chrono::steady_clock::now();
          }) {}

    void on_update(double) override {
        if (!where_ || !target_) {
            return;
        }
        const bool fresh = path_ && path_->waypoint == target_->waypoint &&
                           std::chrono::steady_clock::now() - path_at_ < std::chrono::seconds(1);
        cmd_.publish(fresh ? follow(*path_, *where_) : drive_to(*target_, *where_));
    }

private:
    std::optional<Odom> where_;
    std::optional<Goal> target_;
    std::optional<Path> path_;
    std::chrono::steady_clock::time_point path_at_;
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
