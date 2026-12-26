// The robot: turns speed commands into motion in steps of 5 ms of simulated time, and scans
// the room with its lidar 10 times per simulated second. Publishes the simulated time on
// /clock and runs as fast as /sim_speed asks: 1 is real time, 2 twice as fast, 0 paused.
#include <ihrs/core/log.hpp>
#include "link.hpp"
#include "robot.hpp"
#include "world.hpp"

#include <algorithm>
#include <cstdio>
#include <numbers>
#include <random>

class Sim : public ihrs::core::Node {
public:
    explicit Sim(ihrs::core::NodeHandle node)
        : odom_(node, "/odom"), imu_(node, "/imu"), scan_(node, "/scan"), clock_(node, "/clock"),
          cmd_(node, "/cmd_vel", [this](const Twist& c) {
              command_ = c;
              command_time_ = state_.time;
          }),
          speed_in_(node, "/sim_speed", [this](const SimSpeed& s) { set_speed(s.speed); },
                    ihrs::ipc::Start::Latest) {}

    /// Called 200 times per real second: as many 5 ms steps as the speed asks for.
    void on_update(double dt) override {
        target_ += dt * speed_;
        while (state_.time + kStep / 2 < target_) {
            advance();
        }
        clock_.publish({state_.time, speed_});
    }

    static constexpr double kMaxSpeed = 16.0;

private:
    static constexpr double kStep = 0.005;          // s of simulated time
    static constexpr double kCommandTimeout = 0.3;  // simulated s
    static constexpr int kStepsPerScan = 20;        // 10 Hz

    void set_speed(double speed) {
        speed = std::clamp(speed, 0.0, kMaxSpeed); // NaN is not a speed: keep the old one
        if (speed == speed && speed != speed_) {
            speed == 0 ? ihrs::core::log::info("paused")
                       : ihrs::core::log::info("speed x%g", speed);
            std::fflush(stdout);
            speed_ = speed;
            target_ = state_.time; // no catching up after a pause
        }
    }

    void advance() {
        if (state_.time - command_time_ > kCommandTimeout) {
            command_ = {}; // the controller is gone: stop
        }
        const double before = state_.speed;
        state_ = step(state_, command_, kStep);
        odom_.publish(state_);
        imu_.publish({state_.time, (state_.speed - before) / kStep + noise_(random_),
                      state_.turn_rate + noise_(random_)});
        if (++steps_ % kStepsPerScan == 0) {
            scan_.publish(scan());
        }
    }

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
    double speed_ = 1.0;
    double target_ = 0.0; // simulated time to reach
    std::normal_distribution<double> range_noise_{0.0, 0.01};
    Odom state_;
    Twist command_;
    double command_time_ = 0;
    std::mt19937 random_{42};
    std::normal_distribution<double> noise_{0.0, 0.02};
    Output<Odom> odom_;
    Output<Imu> imu_;
    Output<Scan> scan_;
    Output<SimClock> clock_;
    Input<Twist> cmd_;
    Input<SimSpeed> speed_in_;
};

int main() {
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    Sim sim(ctx.create_node("sim"));
    run(exec, sim, 200);
}
