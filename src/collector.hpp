#pragma once

// The pickup of one rock, as a pure function: state and inputs in, next state and commands
// out, without messaging. Drive to a point 0.5 m short of the rock (a detour), reach over it,
// go down, grip, lift and check, swing over the deck to the bin, drop it, fold the arm.
// Each arm step waits a fixed simulated time, as in test_arm_sim. A /carry picks the rock the
// same way, then holds it over the bin, drives to a spot and sets it down there.

#include "arm.hpp"
#include "messages.hpp"

#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <string>

// New steps go last: their numbers are on /collector.
enum class Step {
    Idle,
    Approach,
    Above,
    Down,
    Squeeze,
    Lift,
    Deck,
    OverBin,
    Release,
    Stow,
    Carry,
    Lower,
    Open
};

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
    case Step::Carry: return "carry";
    case Step::Lower: return "lower";
    case Step::Open: return "open";
    }
    return "?";
}

/// The collector's state in one line, upper case, for viewer3d; "NO /COLLECTOR" before any.
inline std::string collector_line(const std::optional<CollectorState>& s) {
    if (!s) {
        return "NO /COLLECTOR";
    }
    std::string line = "COLLECTOR: ";
    for (const char* c = step_name(static_cast<Step>(s->state)); *c != '\0'; ++c) {
        line += static_cast<char>(std::toupper(static_cast<unsigned char>(*c)));
    }
    if (s->state != static_cast<int>(Step::Idle)) {
        line += " ROCK " + std::to_string(s->target) + "  TRY " + std::to_string(s->tries);
    }
    return line + "  IN BIN " + std::to_string(s->collected) + "  GAVE UP " +
           std::to_string(s->failed) + "  PLACED " + std::to_string(s->placed);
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
    case Step::Carry: return "carrying " + rock;
    case Step::Lower: return "setting " + rock + " down";
    case Step::Open: return "letting go of " + rock;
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

/// The index in r of the rock asked for: -1 the nearest to (x, y) not in `skip`, else that
/// id; -1 if none.
inline int pick_rock(const Rocks& r, double x, double y, double request,
                     const std::set<int>& skip = {}) {
    int best = -1;
    for (int k = 0; k < std::clamp(r.count, 0, kMaxRocks); ++k) {
        if (request >= 0) {
            if (r.rock[k].id == std::lround(request)) {
                return k;
            }
        } else if (skip.count(r.rock[k].id) != 0) {
            continue; // collected: /rocks may list it a while yet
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
    std::optional<CarryRequest> carry; // a /carry that came in
    bool automatic = false;           // --auto
    std::function<bool(double, double)> blocked; // the planners' map: no path ends there
    std::optional<std::array<double, 4>> area;   // the map: min x, min y, max x, max y
};

struct CollectorOutput {
    std::optional<ArmCommand> arm; // while a pickup runs
    std::optional<Detour> detour;  // when it changes
    std::string say;               // a line to print, empty if nothing happened
};

class Collector {
public:
    static constexpr double kStandOff = 0.5;      // m from the rover's centre to the rock
    static constexpr double kLeadIn = 1.1;        // m: from closer, back off to here first
    static constexpr double kAhead = std::numbers::pi / 6; // rad: within, a rock is ahead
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
    static constexpr double kEdgeMargin = 1.2;    // m: stand at least this far inside the map
    static constexpr double kNear = 0.42;         // m: closer, the arm cannot reach down
    static constexpr double kFar = 0.6;           // m: further, a heavy rock slips
    static constexpr double kStill = 0.02;        // m/s, and rad/s x 2.5: stopped
    static constexpr double kTurnStep = 0.2;      // m towards the rock, to come within reach
    static constexpr int kMaxTurns = 3;           // per try
    // m beyond the place, away from the rover: fingers 1 cm or more short of the centre push
    // the rock away, 4.5 cm past it still grip, and the lidar's place leans 3 cm towards it.
    static constexpr double kAimBeyond = 0.02;
    static constexpr double kPlaceAbove = 0.02; // m over where it lay: set down, then let go
    static constexpr double kSlipTime = 0.5;    // s with the grip lost on the way: dropped
    static constexpr double kCarryPerMetre = 10; // s more than kApproachTime, per m to the spot

    CollectorOutput step(const CollectorInput& in) {
        out_ = {};
        if (in.carry) {
            char spot[64];
            std::snprintf(spot, sizeof spot, "(%.2f, %.2f)", in.carry->x, in.carry->y);
            if (step_ != Step::Idle) {
                say("busy with rock " + std::to_string(target_) + ", /carry ignored");
            } else if (!free_at(in, in.carry->x, in.carry->y)) {
                say(std::string("no free place to set it down at ") + spot);
            } else {
                spot_ = {in.carry->x, in.carry->y};
                request(in, in.carry->rock);
                if (step_ == Step::Idle) {
                    spot_.reset();
                }
            }
        } else if (in.request) {
            if (step_ != Step::Idle) {
                say("busy with rock " + std::to_string(target_) + ", /collect ignored");
            } else {
                request(in, *in.request);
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
        return {time,    static_cast<std::int32_t>(step_), step_ == Step::Idle ? -1 : target_,
                tries_,  collected_,
                failed_, placed_};
    }

private:
    /// Starts on the rock asked for (-1 the nearest not yet collected or set down), or says
    /// why not.
    void request(const CollectorInput& in, double rock) {
        const int k = pick_rock(in.rocks, in.odom.x, in.odom.y, rock, collected_ids_);
        if (k < 0) {
            say(rock >= 0 ? "no rock " + std::to_string(std::lround(rock))
                          : std::string("no rocks known"));
        } else {
            start(in, k);
        }
    }

    /// The point the rover works at: the rock, or while carrying, the spot to set it down.
    [[nodiscard]] std::array<double, 3> at() const {
        return carrying_ ? std::array<double, 3>{(*spot_)[0], (*spot_)[1], place_[2]} : place_;
    }

    /// Free to stand at: kEdgeMargin inside the map's edge, and not blocked on its map.
    static bool free_at(const CollectorInput& in, double x, double y) {
        if (in.area && (x < (*in.area)[0] + kEdgeMargin || y < (*in.area)[1] + kEdgeMargin ||
                        x > (*in.area)[2] - kEdgeMargin || y > (*in.area)[3] - kEdgeMargin)) {
            return false; // past the edge the ground ends
        }
        return !in.blocked || !in.blocked(x, y);
    }

    void say(const std::string& line) {
        out_.say += (out_.say.empty() ? "" : "\n") + line;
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
        if (!side(in, false)) {
            say("no free place to stand beside rock " + std::to_string(target_));
            ++failed_;
            gave_up_[target_] += 2; // --auto leaves it alone
            return;
        }
        come_in(in);
    }

    /// Drives to at(); if already close and not facing it, in straight from kLeadIn.
    bool come_in(const CollectorInput& in) {
        const auto p = at();
        const double dx = p[0] - in.odom.x;
        const double dy = p[1] - in.odom.y;
        const double bearing =
            std::remainder(std::atan2(dy, dx) - in.odom.theta, 2 * std::numbers::pi);
        return approach(in, std::hypot(dx, dy) < kLeadIn - 0.1 && std::abs(bearing) > kAhead);
    }

    /// The target's place from /rocks, if it is still there; else the last one.
    void refresh_place(const CollectorInput& in) {
        for (int k = 0; k < std::clamp(in.rocks.count, 0, kMaxRocks); ++k) {
            if (in.rocks.rock[k].id == target_) {
                place_ = {in.rocks.rock[k].x, in.rocks.rock[k].y, in.rocks.rock[k].z};
            }
        }
    }

    /// A detour to kStandOff short of the rock, on the line from the rover; with `lead_in`,
    /// first to kLeadIn from it, so that the rover drives the last 0.6 m straight at it.
    /// Returns false, leaving the step as it was, if there is no free place to stand.
    bool approach(const CollectorInput& in, bool lead_in) {
        const auto from = side(in, lead_in);
        if (!from) {
            return false;
        }
        side_ = *from;
        lead_in_ = lead_in;
        turns_ = 0;
        turning_ = false;
        detour_to(lead_in ? kLeadIn : kStandOff);
        tilted_since_.reset();
        if (carrying_) {
            char spot[64];
            std::snprintf(spot, sizeof spot, " to (%.2f, %.2f)", (*spot_)[0], (*spot_)[1]);
            go(Step::Carry, in.time, spot);
        } else {
            go(Step::Approach, in.time);
        }
        return true;
    }

    /// The direction from the rock to stand in: the rover's side if the map leaves the
    /// stand-off point (and with `lead_in` the lead-in one) free and kEdgeMargin inside its
    /// edge, else the nearest such one, in 15 degree steps; none if all are blocked.
    std::optional<std::array<double, 2>> side(const CollectorInput& in, bool lead_in) const {
        const auto p = at();
        double towards = std::atan2(in.odom.y - p[1], in.odom.x - p[0]);
        if (std::hypot(in.odom.x - p[0], in.odom.y - p[1]) < 1e-6) {
            towards = in.odom.theta + std::numbers::pi; // on top of it: the way it came
        }
        const auto free = [&](double c, double s, double distance) {
            return free_at(in, p[0] + distance * c, p[1] + distance * s);
        };
        for (int k = 0; k <= 12; ++k) {
            for (const int sign : {1, -1}) {
                const double a = towards + sign * k * std::numbers::pi / 12;
                const double c = std::cos(a);
                const double s = std::sin(a);
                if (free(c, s, kStandOff) && (!lead_in || free(c, s, kLeadIn))) {
                    return std::array<double, 2>{c, s};
                }
            }
        }
        return std::nullopt;
    }

    /// A detour to where the rover is: it stops there (a new goal has no path yet).
    void hold_here(const CollectorInput& in) {
        detour_ = {in.odom.x, in.odom.y, ++detours_, 1};
        out_.detour = detour_;
    }

    /// A detour to the point `distance` from at(), on the chosen side.
    void detour_to(double distance) {
        const auto p = at();
        detour_ = {p[0] + distance * side_[0], p[1] + distance * side_[1], ++detours_, 1};
        out_.detour = detour_;
    }

    void go(Step next, double time, const std::string& detail = "") {
        step_ = next;
        since_ = time;
        if (next != Step::Idle) {
            say(step_line(next, target_) + detail +
                (tries_ > 1 ? " (try " + std::to_string(tries_) + ")" : std::string()));
        }
    }

    /// The arm over the rock's place, `up` above its centre, in the rover's frame now: kAimBeyond
    /// further out than the place, as fingers closing behind the centre push the rock away.
    std::optional<ArmCommand> over_rock(const Pose3d& pose, double up, double opening) const {
        const auto local = to_rover_frame(pose, place_[0], place_[1], place_[2]);
        const double out = std::max(std::hypot(local[0], local[1]), 1e-6);
        return arm_reach(local[0] * (1 + kAimBeyond / out), local[1] * (1 + kAimBeyond / out),
                         local[2] + up, std::numbers::pi / 2, 0, opening);
    }

    void fail(const CollectorInput& in, std::string why) {
        if (carrying_) { // the rock is held: no retry; the arm opens over the bin as it folds
            say("gave up carrying rock " + std::to_string(target_) + ": " + why);
            ++failed_;
            ++gave_up_[target_];
            finish();
            return;
        }
        if (tries_ < kMaxTries) {
            say("rock " + std::to_string(target_) + ": " + why + ", trying again");
            ++tries_;
            refresh_place(in);
            if (approach(in, true)) {
                return;
            }
            why += ", and no free place to come in from";
        }
        say("gave up on rock " + std::to_string(target_) + ": " + why);
        ++failed_;
        ++gave_up_[target_];
        finish();
    }

    void finish() {
        carrying_ = false;
        spot_.reset();
        slip_since_.reset();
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
        case Step::Approach:
        case Step::Carry: { // to the rock, or holding it, to the spot (at())
            if (carrying_) {
                if (slipped(in)) {
                    break;
                }
            } else {
                refresh_place(in);
            }
            const auto p = at();
            const double limit = carrying_ ? time_limit_ : kApproachTime;
            const bool there =
                std::hypot(detour_.x - in.odom.x, detour_.y - in.odom.y) < kHoldDistance;
            const double to_rock = std::hypot(p[0] - in.odom.x, p[1] - in.odom.y);
            const bool in_reach = to_rock >= kNear && to_rock <= kFar;
            const double bearing = std::remainder(
                std::atan2(p[1] - in.odom.y, p[0] - in.odom.x) - in.odom.theta,
                2 * std::numbers::pi);
            if (lead_in_) { // backing off, before coming in straight
                if (there) {
                    lead_in_ = false;
                    detour_to(kStandOff);
                    since_ = in.time;
                } else if (in_step > limit) {
                    fail(in, "could not get there");
                }
                break;
            }
            if (turning_) { // done once it faces the rock, in the arm's reach
                if ((std::abs(bearing) <= kAhead && to_rock <= kFar) || there) {
                    turning_ = false;
                    hold_here(in);
                } else if (in_step > limit) {
                    fail(in, "could not line up with it");
                }
                break;
            }
            if (!there) {
                if (in_reach) {
                    hold_here(in); // the path follower circles more than it stops
                } else if (in_step > limit) {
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
            if (std::abs(in.odom.speed) > kStill || std::abs(in.odom.turn_rate) > 2.5 * kStill) {
                break; // still rolling: the arm's targets would move with it
            }
            const auto local = to_rover_frame(in.pose, p[0], p[1], p[2]);
            const bool facing = std::abs(std::atan2(local[1], local[0])) <= kAhead;
            if (!facing || to_rock < kNear) {
                // Facing away, or too close to reach down: back off and come in straight
                // again (a short turn towards it would not do: the controller holds within
                // kHoldDistance, so the rover would hardly move).
                if (turns_ >= kMaxTurns) {
                    fail(in, "could not line up with it");
                    break;
                }
                ++turns_;
                lead_in_ = true;
                since_ = in.time; // a fresh time limit to get there
                detour_to(kLeadIn);
                say(carrying_ ? std::string("backing off from the spot")
                              : "backing off from rock " + std::to_string(target_));
                break;
            }
            if (to_rock > kFar) {
                // Facing it but too far: a short detour towards it.
                if (turns_ >= kMaxTurns) {
                    fail(in, "could not line up with it");
                    break;
                }
                ++turns_;
                turning_ = true;
                const double dx = p[0] - in.odom.x;
                const double dy = p[1] - in.odom.y;
                const double d = std::max(std::hypot(dx, dy), 1e-6);
                detour_ = {in.odom.x + kTurnStep * dx / d, in.odom.y + kTurnStep * dy / d,
                           ++detours_, 1};
                out_.detour = detour_;
                say(carrying_ ? std::string("moving closer to the spot")
                              : "moving closer to rock " + std::to_string(target_));
                break;
            }
            if (carrying_) { // over the deck first, then down (Lower)
                command_ = *arm_reach(0.45, 0, 0.30, std::numbers::pi / 2, 0, 0);
                go(Step::Lower, in.time);
                break;
            }
            const auto above = over_rock(in.pose, kAbove, kMaxOpening);
            char where[48];
            std::snprintf(where, sizeof where, "%.2f m away, %.0f degrees off",
                          std::hypot(local[0], local[1]),
                          std::abs(std::atan2(local[1], local[0])) * 180 / std::numbers::pi);
            if (!above || !over_rock(in.pose, -kBelow, kMaxOpening) ||
                !over_rock(in.pose, kLift, 0)) {
                fail(in, std::string("out of the arm's reach (") + where + ")");
                break;
            }
            command_ = *above;
            go(Step::Above, in.time, std::string(" (") + where + ")");
            break;
        }
        case Step::Above:
            if (in_step >= 3) {
                // From the pose now: it may have settled a little since.
                command_ = over_rock(in.pose, -kBelow, kMaxOpening).value_or(command_);
                held_z_ = to_rover_frame(in.pose, place_[0], place_[1], place_[2])[2];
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
                command_ = over_rock(in.pose, kLift, 0).value_or(command_);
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
            if (spot_ && slipped(in)) {
                break;
            }
            if (in_step >= 3) {
                command_ = arm_over_bin();
                command_.opening = 0;
                go(Step::OverBin, in.time);
            }
            break;
        case Step::OverBin:
            if (spot_) { // held over the bin, on the way to the spot
                if (slipped(in)) {
                    break;
                }
                if (in_step >= 6) {
                    carrying_ = true;
                    time_limit_ = kApproachTime +
                                  kCarryPerMetre * std::hypot((*spot_)[0] - in.odom.x,
                                                              (*spot_)[1] - in.odom.y);
                    if (!come_in(in)) {
                        fail(in, "no free place to stand by the spot");
                    }
                }
                break;
            }
            if (in_step >= 6) {
                command_.opening = kMaxOpening;
                go(Step::Release, in.time);
            }
            break;
        case Step::Lower: // 3 s over the deck, then 3 s down to just over the ground
            if (in_step >= 6) {
                command_.opening = kMaxOpening;
                go(Step::Open, in.time);
            } else if (in_step >= 3) {
                const auto local = to_rover_frame(in.pose, (*spot_)[0], (*spot_)[1], 0);
                const auto low = arm_reach(local[0], local[1], held_z_ - kBelow + kPlaceAbove,
                                           std::numbers::pi / 2, 0, 0);
                if (!low) {
                    fail(in, "the spot is out of the arm's reach");
                    break;
                }
                command_ = *low;
            }
            break;
        case Step::Open:
            if (in_step >= 3) {
                command_ = arm_stow();
                go(Step::Stow, in.time);
            }
            break;
        case Step::Release:
            if (in_step >= 3) {
                command_ = arm_stow();
                go(Step::Stow, in.time);
            }
            break;
        case Step::Stow:
            if (in_step >= 3 && spot_) {
                ++placed_;
                collected_ids_.insert(target_); // /collect -1 and --auto leave it there
                char spot[64];
                std::snprintf(spot, sizeof spot, "(%.2f, %.2f)", (*spot_)[0], (*spot_)[1]);
                say("rock " + std::to_string(target_) + " set down at " + spot + " (" +
                    std::to_string(placed_) + " placed)");
                finish();
            } else if (in_step >= 3) {
                ++collected_;
                collected_ids_.insert(target_);
                say("rock " + std::to_string(target_) + " in the bin (" +
                    std::to_string(collected_) + " collected)");
                finish();
            }
            break;
        }
    }

    /// While a rock is held for a carry: true, having given it up, once the grip has been
    /// lost for kSlipTime.
    bool slipped(const CollectorInput& in) {
        const bool lost = in.arm.opening <= kHeldOpening || in.arm.pad[0] < kPressing ||
                          in.arm.pad[1] < kPressing;
        if (!lost) {
            slip_since_.reset();
            return false;
        }
        if (!slip_since_) {
            slip_since_ = in.time;
        }
        if (in.time - *slip_since_ < kSlipTime) {
            return false;
        }
        say("dropped rock " + std::to_string(target_) + " on the way");
        ++failed_;
        ++gave_up_[target_];
        finish();
        return true;
    }

    Step step_ = Step::Idle;
    double since_ = 0; // when the step began
    int target_ = -1;
    int tries_ = 0;
    int collected_ = 0;
    int failed_ = 0;
    int placed_ = 0;
    int detours_ = 0;
    std::array<double, 3> place_{}; // the target's centre, world
    std::optional<std::array<double, 2>> spot_; // a /carry's spot, world
    bool carrying_ = false;          // the rock held, on the way to spot_
    double held_z_ = 0;              // the rock's centre in the rover frame when gripped
    double time_limit_ = 0;          // s to get to the spot while carrying
    std::optional<double> slip_since_;
    bool lead_in_ = false;          // driving to kLeadIn, before kStandOff
    int turns_ = 0;                 // turns to face the rock, this try
    bool turning_ = false;          // driving at a turn's detour
    std::array<double, 2> side_{};  // from the rock to where the rover stands, unit
    std::optional<double> tilted_since_;
    Detour detour_{};
    ArmCommand command_{};
    std::set<int> collected_ids_; // in the bin or set down
    std::map<int, int> gave_up_; // pickups given up, per rock id
    CollectorOutput out_;
};
