// Steers the robot towards the current goal, 50 times per second.
#include "link.hpp"
#include "robot.hpp"

#include <optional>

class Controller : public ihrs::core::Node {
public:
    Controller(ihrs::core::Executor& exec, ihrs::core::NodeHandle node)
        : cmd_(node, "/cmd_vel"),
          odom_(exec, node, "/odom", [this](const Odom& o) { where_ = o; }),
          goal_(exec, node, "/goal", [this](const Goal& g) { target_ = g; }) {}

    void on_update(double) override {
        if (where_ && target_) {
            cmd_.publish(drive_to(*target_, *where_));
        }
    }

private:
    std::optional<Odom> where_;
    std::optional<Goal> target_;
    Output<Twist> cmd_;
    Input<Odom> odom_;
    Input<Goal> goal_;
};

int main() {
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    Controller controller(exec, ctx.create_node("controller"));
    run(exec, controller, 50);
}
