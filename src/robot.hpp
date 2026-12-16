#pragma once

// The robot without any messaging: physics, steering and route.

#include "messages.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <utility>
#include <vector>

inline constexpr double kMaxWheelSpeed = 1.0; // m/s
inline constexpr double kWheelBase = 0.3;     // distance between the wheels
inline constexpr double kMotorLag = 0.1;      // seconds to get close to a new speed

/// Same angle in [-pi, pi].
inline double wrap(double angle) { return std::remainder(angle, 2 * std::numbers::pi); }

/// Moves a two-wheeled robot forward by `dt` seconds.
inline Odom step(Odom s, const Twist& cmd, double dt) {
    const auto wheel = [](double v) { return std::clamp(v, -kMaxWheelSpeed, kMaxWheelSpeed); };
    const double left = wheel(cmd.speed - cmd.turn_rate * kWheelBase / 2);
    const double right = wheel(cmd.speed + cmd.turn_rate * kWheelBase / 2);
    const double blend = 1 - std::exp(-dt / kMotorLag);
    s.speed += ((left + right) / 2 - s.speed) * blend;
    s.turn_rate += ((right - left) / kWheelBase - s.turn_rate) * blend;
    s.theta = wrap(s.theta + s.turn_rate * dt);
    s.x += s.speed * std::cos(s.theta) * dt;
    s.y += s.speed * std::sin(s.theta) * dt;
    s.time += dt;
    return s;
}

/// Turns towards the goal, and drives faster the better it is lined up.
inline Twist drive_to(const Goal& goal, const Odom& s) {
    const double dx = goal.x - s.x;
    const double dy = goal.y - s.y;
    const double error = wrap(std::atan2(dy, dx) - s.theta);
    const double wanted = std::min(0.8, 1.5 * std::hypot(dx, dy));
    return {wanted * std::max(0.0, std::cos(error)), std::clamp(3 * error, -3.0, 3.0)};
}

/// A closed loop of waypoints.
class Route {
public:
    explicit Route(std::vector<std::pair<double, double>> points) : points_(std::move(points)) {}

    [[nodiscard]] Goal goal() const {
        const auto [x, y] = points_[next_];
        return {x, y, static_cast<int>(next_), laps_};
    }

    /// Moves on to the next waypoint if the robot is at the current one.
    bool advance(const Odom& s) {
        const Goal g = goal();
        if (std::hypot(g.x - s.x, g.y - s.y) > kArrived) {
            return false;
        }
        next_ = (next_ + 1) % points_.size();
        laps_ += next_ == 0 ? 1 : 0;
        return true;
    }

private:
    static constexpr double kArrived = 0.15;
    std::vector<std::pair<double, double>> points_;
    std::size_t next_ = 0;
    int laps_ = 0;
};
