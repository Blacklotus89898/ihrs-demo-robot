// The robot: turns speed commands into motion, 200 times per second, and scans the room
// with its lidar 10 times per second.
#include "link.hpp"
#include "robot.hpp"
#include "world.hpp"

#include <algorithm>
#include <numbers>
#include <random>

class Sim : public ihrs::core::Node {
public:
    explicit Sim(ihrs::core::NodeHandle node)
        : odom_(node, "/odom"), imu_(node, "/imu"), scan_(node, "/scan"),
          cmd_(node, "/cmd_vel", [this](const Twist& c) {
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
        if (++steps_ % kStepsPerScan == 0) {
            scan_.publish(scan());
        }
    }

private:
    static constexpr double kCommandTimeout = 0.3;
    static constexpr int kStepsPerScan = 20; // 10 Hz at 200 Hz

    Scan scan() {
        Scan s{state_.time, state_.x, state_.y, state_.theta, {}};
        for (int i = 0; i < kBeams; ++i) {
            const double angle = state_.theta + i * 2 * std::numbers::pi / kBeams;
            const double r = cast_ray(world_, state_.x, state_.y, angle, kLidarRange);
            // A hit is a little off; a miss stays exactly at the range, so it reads as one.
            s.range[i] = static_cast<float>(r < kLidarRange
                                                ? std::min(r + range_noise_(random_), kLidarRange - 1e-3)
                                                : kLidarRange);
        }
        return s;
    }

    World world_ = demo_world();
    long steps_ = 0;
    std::normal_distribution<double> range_noise_{0.0, 0.01};
    Odom state_;
    Twist command_;
    double command_time_ = 0;
    std::mt19937 random_{42};
    std::normal_distribution<double> noise_{0.0, 0.02};
    Output<Odom> odom_;
    Output<Imu> imu_;
    Output<Scan> scan_;
    Input<Twist> cmd_;
};

int main() {
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    Sim sim(ctx.create_node("sim"));
    run(exec, sim, 200);
}
