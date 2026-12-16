// The robot: turns speed commands into motion, 200 times per second.
#include "link.hpp"
#include "robot.hpp"

#include <random>

class Sim : public ihrs::core::Node {
public:
    Sim(ihrs::core::Executor& exec, ihrs::core::NodeHandle node)
        : odom_(node, "/odom"), imu_(node, "/imu"),
          cmd_(exec, node, "/cmd_vel", [this](const Twist& c) {
              command_ = c;
              command_time_ = state_.time;
          }) {}

    void on_update(double dt) override {
        if (state_.time - command_time_ > kCommandTimeout) {
            command_ = {}; // the controller is gone: stop
        }
        const double before = state_.speed;
        state_ = step(state_, command_, dt);
        odom_.publish(state_);
        imu_.publish({state_.time, (state_.speed - before) / dt + noise_(random_),
                      state_.turn_rate + noise_(random_)});
    }

private:
    static constexpr double kCommandTimeout = 0.3;
    Odom state_;
    Twist command_;
    double command_time_ = 0;
    std::mt19937 random_{42};
    std::normal_distribution<double> noise_{0.0, 0.02};
    Output<Odom> odom_;
    Output<Imu> imu_;
    Input<Twist> cmd_;
};

int main() {
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    Sim sim(exec, ctx.create_node("sim"));
    run(exec, sim, 200);
}
