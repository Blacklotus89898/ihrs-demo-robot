#pragma once

// The pickup of one rock, as a pure function: state and inputs in, next state and commands
// out, without messaging. Drive to a point 0.6 m short of the rock (a detour), reach over it,
// go down, grip, lift and check, swing over the deck to the bin, drop it, fold the arm.
// Each arm step waits a fixed simulated time, as in test_arm_sim.

#include "arm.hpp"
#include "messages.hpp"

#include <array>
#include <cmath>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <string>

enum class Step { Idle, Approach, Above, Down, Squeeze, Lift, Deck, OverBin, Release, Stow };

/// A short name for each step, for the viewer.
inline const char* step_name(Step s) {
    switch (s) {
    case Step::Idle: return "idle";
    case Step::Approach: return "approach";
    case Step::Above: return "above";
    case Step::Down: return "down";
    case Step::Squeeze: return "squeeze";
    case Step::Lift: return "lift";
    case Step::Deck: return "deck";
    case Step::OverBin: return "over bin";
    case Step::Release: return "release";
    case Step::Stow: return "stow";
    }
    return "?";
}

/// What the collector is doing at each step, in plain words, about rock `id`.
inline std::string step_line(Step s, int id) {
    const std::string rock = "rock " + std::to_string(id);
    switch (s) {
    case Step::Idle: return "idle";
    case Step::Approach: return "driving to " + rock;
    case Step::Above: return "reaching over " + rock;
    case Step::Down: return "lowering the gripper onto " + rock;
    case Step::Squeeze: return "gripping " + rock;
    case Step::Lift: return "lifting " + rock;
    case Step::Deck: return "carrying " + rock + " over the deck";
    case Step::OverBin: return "holding " + rock + " over the bin";
    case Step::Release: return "dropping " + rock + " in the bin";
    case Step::Stow: return "folding the arm";
    }
    return "?";
}

/// A world point in the rover's frame (x ahead, y left, z up), from its pose.
inline std::array<double, 3> to_rover_frame(const Pose3d& p, double x, double y, double z) {
    const double d[3] = {x - p.x, y - p.y, z - p.z};
    const double cr = std::cos(p.roll), sr = std::sin(p.roll);
    const double cp = std::cos(p.pitch), sp = std::sin(p.pitch);
    const double cy = std::cos(p.yaw), sy = std::sin(p.yaw);
    // R = Rz(yaw) Ry(pitch) Rx(roll); the rover frame is R transposed times d.
    const double r[3][3] = {{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
                            {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
                            {-sp, cp * sr, cp * cr}};
    std::array<double, 3> out{};
    for (int a = 0; a < 3; ++a) {
        out[static_cast<std::size_t>(a)] = r[0][a] * d[0] + r[1][a] * d[1] + r[2][a] * d[2];
    }
    return out;
}

/// The index in r of the rock asked for: -1 the nearest to (x, y), else that id; -1 if none.
inline int pick_rock(const Rocks& r, double x, double y, double request) {
    int best = -1;
    for (int k = 0; k < std::clamp(r.count, 0, kMaxRocks); ++k) {
        if (request >= 0) {
            if (r.rock[k].id == std::lround(request)) {
                return k;
            }
        } else if (best < 0 || std::hypot(r.rock[k].x - x, r.rock[k].y - y) <
                                   std::hypot(r.rock[best].x - x, r.rock[best].y - y)) {
            best = k;
        }
    }
    return best;
}

/// How far (x, y) is from the segment a-b.
inline double distance_to_leg(double x, double y, double ax, double ay, double bx, double by) {
    const double vx = bx - ax;
    const double vy = by - ay;
    const double length2 = vx * vx + vy * vy;
    const double s =
        length2 > 0 ? std::clamp(((x - ax) * vx + (y - ay) * vy) / length2, 0.0, 1.0) : 0.0;
    return std::hypot(ax + s * vx - x, ay + s * vy - y);
}

struct CollectorInput {
    double time = 0;
    Pose3d pose;
    Odom odom;
    ArmState arm;
    Rocks rocks;
    std::optional<Goal> route_goal;   // where the route goes next (for --auto)
    std::optional<double> request;    // a /collect that came in: -1 nearest, else an id
    bool automatic = false;           // --auto
};

struct CollectorOutput {
    std::optional<ArmCommand> arm; // while a pickup runs
    std::optional<Detour> detour;  // when it changes
    std::string say;               // a line to print, empty if nothing happened
};

class Collector {
public:
    static constexpr double kStandOff = 0.6;      // m from the rover's centre to the rock
    static constexpr double kAbove = 0.10;        // m over the rock's centre before going down
    static constexpr double kBelow = 0.01;        // m under its centre: where the fingers close
    static constexpr double kLift = 0.20;         // m over its centre, to check the grip
    static constexpr double kGripped = 5;         // N on each pad: gripped
    static constexpr double kPressing = 1;        // N on each pad after the lift: still held
    static constexpr double kHeldOpening = 0.02;  // m: closed tighter, it holds nothing
    static constexpr double kMaxTilt = 15 * std::numbers::pi / 180;
    static constexpr double kTiltWait = 10;       // s tilted before the try fails
    static constexpr double kApproachTime = 60;   // s to get there before the try fails
    static constexpr int kMaxTries = 3;           // the first and 2 retries
    static constexpr double kAutoReach = 2;       // m from the leg, for --auto

    CollectorOutput step(const CollectorInput& in) {
        out_ = {};
        if (in.request) {
            if (step_ != Step::Idle) {
                say("busy with rock " + std::to_string(target_) + ", /collect ignored");
            } else {
                const int k = pick_rock(in.rocks, in.odom.x, in.odom.y, *in.request);
                if (k < 0) {
                    say(*in.request >= 0 ? "no rock " + std::to_string(std::lround(*in.request))
                                         : std::string("no rocks known"));
                } else {
                    start(in, k);
                }
            }
        } else if (step_ == Step::Idle && in.automatic && in.route_goal) {
            const int k = auto_rock(in);
            if (k >= 0) {
                start(in, k);
            }
        }
        if (step_ != Step::Idle) {
            advance(in);
        }
        if (step_ != Step::Idle) {
            out_.arm = command_;
        }
        return out_;
    }

    [[nodiscard]] CollectorState state(double time) const {
        return {time,  static_cast<std::int32_t>(step_), step_ == Step::Idle ? -1 : target_,
                tries_, collected_, failed_, 0};
    }

private:
    void say(const std::string& line) {
        out_.say += (out_.say.empty() ? "" : "\n") + std::string("collector: ") + line;
    }

    /// The nearest rock within kAutoReach of the leg from the rover to the route's goal, not
    /// collected and not given up on twice; -1 if none.
    int auto_rock(const CollectorInput& in) const {
        int best = -1;
        double best_d = 0;
        for (int k = 0; k < std::clamp(in.rocks.count, 0, kMaxRocks); ++k) {
            const RockInfo& r = in.rocks.rock[k];
            const auto failures = gave_up_.find(r.id);
            if (collected_ids_.count(r.id) != 0 ||
                (failures != gave_up_.end() && failures->second >= 2) ||
                distance_to_leg(r.x, r.y, in.odom.x, in.odom.y, in.route_goal->x,
                                in.route_goal->y) > kAutoReach) {
                continue;
            }
            const double d = std::hypot(r.x - in.odom.x, r.y - in.odom.y);
            if (best < 0 || d < best_d) {
                best = k;
                best_d = d;
            }
        }
        return best;
    }

    void start(const CollectorInput& in, int k) {
        target_ = in.rocks.rock[k].id;
        tries_ = 1;
        refresh_place(in);
        approach(in);
    }

    /// The target's place from /rocks, if it is still there; else the last one.
    void refresh_place(const CollectorInput& in) {
        for (int k = 0; k < std::clamp(in.rocks.count, 0, kMaxRocks); ++k) {
            if (in.rocks.rock[k].id == target_) {
                place_ = {in.rocks.rock[k].x, in.rocks.rock[k].y, in.rocks.rock[k].z};
            }
        }
    }

    /// A detour to kStandOff short of the rock, or to where the rover is if it is closer.
    void approach(const CollectorInput& in) {
        const double dx = place_[0] - in.odom.x;
        const double dy = place_[1] - in.odom.y;
        const double d = std::hypot(dx, dy);
        const double keep = d > kStandOff ? (d - kStandOff) / d : 0;
        detour_ = {in.odom.x + keep * dx, in.odom.y + keep * dy, ++detours_, 1};
        out_.detour = detour_;
        tilted_since_.reset();
        go(Step::Approach, in.time);
    }

    void go(Step next, double time) {
        step_ = next;
        since_ = time;
        if (next != Step::Idle) {
            say(step_line(next, target_) + (tries_ > 1 ? " (try " + std::to_string(tries_) + ")"
                                                        : std::string()));
        }
    }

    /// The arm over the rock's place, `up` above its centre, in the rover's frame now.
    std::optional<ArmCommand> over_rock(const Pose3d& pose, double up, double opening) const {
        const auto local = to_rover_frame(pose, place_[0], place_[1], place_[2]);
        return arm_reach(local[0], local[1], local[2] + up, std::numbers::pi / 2, 0, opening);
    }

    void fail(const CollectorInput& in, const std::string& why) {
        if (tries_ < kMaxTries) {
            say("rock " + std::to_string(target_) + ": " + why + ", trying again");
            ++tries_;
            refresh_place(in);
            approach(in);
            return;
        }
        say("gave up on rock " + std::to_string(target_) + ": " + why);
        ++failed_;
        ++gave_up_[target_];
        finish();
    }

    void finish() {
        command_ = arm_stow();
        out_.arm = command_;
        detour_.active = 0;
        out_.detour = detour_;
        step_ = Step::Idle;
    }

    void advance(const CollectorInput& in) {
        const double in_step = in.time - since_;
        switch (step_) {
        case Step::Idle:
            break;
        case Step::Approach: {
            refresh_place(in);
            if (std::hypot(detour_.x - in.odom.x, detour_.y - in.odom.y) >= kHoldDistance) {
                if (in_step > kApproachTime) {
                    fail(in, "could not get there");
                }
                break;
            }
            if (std::max(std::abs(in.pose.roll), std::abs(in.pose.pitch)) > kMaxTilt) {
                if (!tilted_since_) {
                    tilted_since_ = in.time;
                    say("tilted over 15 degrees, waiting");
                } else if (in.time - *tilted_since_ > kTiltWait) {
                    fail(in, "tilted too long");
                }
                break;
            }
            const auto above = over_rock(in.pose, kAbove, kMaxOpening);
            const auto around = over_rock(in.pose, -kBelow, kMaxOpening);
            const auto lifted = over_rock(in.pose, kLift, 0);
            if (!above || !around || !lifted) {
                fail(in, "out of the arm's reach");
                break;
            }
            command_ = *above;
            down_ = *around;
            lifted_ = *lifted;
            go(Step::Above, in.time);
            break;
        }
        case Step::Above:
            if (in_step >= 3) {
                command_ = down_;
                go(Step::Down, in.time);
            }
            break;
        case Step::Down:
            if (in_step >= 2) {
                command_.opening = 0;
                go(Step::Squeeze, in.time);
            }
            break;
        case Step::Squeeze:
            if ((in.arm.pad[0] > kGripped && in.arm.pad[1] > kGripped) || in_step >= 2) {
                command_ = lifted_;
                go(Step::Lift, in.time);
            }
            break;
        case Step::Lift:
            if (in_step >= 3) {
                if (in.arm.opening > kHeldOpening && in.arm.pad[0] > kPressing &&
                    in.arm.pad[1] > kPressing) {
                    command_ = *arm_reach(0.45, 0, 0.30, std::numbers::pi / 2, 0, 0);
                    go(Step::Deck, in.time);
                } else {
                    fail(in, "nothing in the gripper");
                }
            }
            break;
        case Step::Deck:
            if (in_step >= 3) {
                command_ = arm_over_bin();
                command_.opening = 0;
                go(Step::OverBin, in.time);
            }
            break;
        case Step::OverBin:
            if (in_step >= 6) {
                command_.opening = kMaxOpening;
                go(Step::Release, in.time);
            }
            break;
        case Step::Release:
            if (in_step >= 3) {
                command_ = arm_stow();
                go(Step::Stow, in.time);
            }
            break;
        case Step::Stow:
            if (in_step >= 3) {
                ++collected_;
                collected_ids_.insert(target_);
                say("rock " + std::to_string(target_) + " in the bin (" +
                    std::to_string(collected_) + " collected)");
                finish();
            }
            break;
        }
    }

    Step step_ = Step::Idle;
    double since_ = 0; // when the step began
    int target_ = -1;
    int tries_ = 0;
    int collected_ = 0;
    int failed_ = 0;
    int detours_ = 0;
    std::array<double, 3> place_{}; // the target's centre, world
    std::optional<double> tilted_since_;
    Detour detour_{};
    ArmCommand command_{};
    ArmCommand down_{};
    ArmCommand lifted_{};
    std::set<int> collected_ids_;
    std::map<int, int> gave_up_; // pickups given up, per rock id
    CollectorOutput out_;
};
