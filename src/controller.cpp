// Steers the robot towards the current goal, 50 times per second (through mux).
#include "link.hpp"
#include "robot.hpp"

#include <optional>

class Controller : public ihrs::core::Node {
public:
    explicit Controller(ihrs::core::NodeHandle node)
        : cmd_(node, "/cmd_vel_auto"),
          odom_(node, "/odom", [this](const Odom& o) { where_ = o; }),
          goal_(node, "/goal", [this](const Goal& g) { target_ = g; }, ihrs::ipc::Start::Latest) {}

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
    Controller controller(ctx.create_node("controller"));
    run(exec, controller, 50);
}
