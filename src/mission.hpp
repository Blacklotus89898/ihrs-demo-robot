#pragma once

// A mission: a list of steps the rover works through by itself (docs/design/missions.md). The
// file and the steps are plain C++ so tests can check them without the programs; mission.cpp
// runs them in the stack.

#include "collector.hpp"
#include "messages.hpp"
#include "planning.hpp"

#include <cmath>
#include <cstdlib>
#include <functional>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

enum class StepKind { DriveTo, Pick, Wait, Return, Carry };

/// The word for a step in a mission file.
inline const char* step_text(StepKind k) {
    switch (k) {
    case StepKind::DriveTo: return "drive_to";
    case StepKind::Pick: return "pick";
    case StepKind::Wait: return "wait";
    case StepKind::Return: return "return";
    case StepKind::Carry: return "carry";
    }
    return "?";
}

/// One line of a mission file.
struct MissionStep {
    StepKind kind{StepKind::Wait};
    double x = 0, y = 0; // drive_to; carry: the spot
    int rock = -1;       // pick, carry: a rock's id, -1 the nearest
    double seconds = 0;  // wait
    int line = 0;        // in the file, from 1
};

namespace mission_detail {

/// The whole word as a finite number, or nothing.
inline std::optional<double> number(const std::string& word) {
    char* end = nullptr;
    const double v = std::strtod(word.c_str(), &end);
    if (word.empty() || *end != '\0' || !std::isfinite(v)) {
        return std::nullopt;
    }
    return v;
}

} // namespace mission_detail

/// The steps of a mission file: one per line, `#` starts a comment. On a mistake, nothing, and
/// `error` says "name:line: why".
inline std::optional<std::vector<MissionStep>>
parse_mission(const std::string& text, const std::string& name, std::string& error) {
    using mission_detail::number;
    std::vector<MissionStep> steps;
    std::istringstream lines(text);
    int line_no = 0;
    for (std::string line; std::getline(lines, line);) {
        ++line_no;
        line = line.substr(0, line.find('#'));
        std::istringstream in(line);
        std::vector<std::string> words;
        for (std::string w; in >> w;) {
            words.push_back(w);
        }
        if (words.empty()) {
            continue;
        }
        const auto fail = [&](const std::string& why) {
            error = name + ":" + std::to_string(line_no) + ": " + why;
            return std::nullopt;
        };
        MissionStep s;
        s.line = line_no;
        std::size_t wanted = 1;
        const std::string& word = words[0];
        if (word == "drive_to") {
            s.kind = StepKind::DriveTo;
            const auto x = words.size() > 1 ? number(words[1]) : std::nullopt;
            const auto y = words.size() > 2 ? number(words[2]) : std::nullopt;
            if (!x || !y) {
                return fail("drive_to needs x y");
            }
            s.x = *x;
            s.y = *y;
            wanted = 3;
        } else if (word == "pick") {
            s.kind = StepKind::Pick;
            const auto id = words.size() > 1 ? number(words[1]) : std::nullopt;
            if (words.size() > 1 && words[1] == "nearest") {
                s.rock = -1;
            } else if (id && *id >= 0 && *id == std::floor(*id) && *id < 1e6) {
                s.rock = static_cast<int>(*id);
            } else {
                return fail("pick needs 'nearest' or a rock id");
            }
            wanted = 2;
        } else if (word == "carry") {
            s.kind = StepKind::Carry;
            const auto id = words.size() > 1 ? number(words[1]) : std::nullopt;
            const auto x = words.size() > 3 ? number(words[3]) : std::nullopt;
            const auto y = words.size() > 4 ? number(words[4]) : std::nullopt;
            const bool rock_ok = words.size() > 1 && (words[1] == "nearest" ||
                                                      (id && *id >= 0 && *id == std::floor(*id) &&
                                                       *id < 1e6));
            if (!rock_ok || words.size() < 5 || words[2] != "to" || !x || !y) {
                return fail("carry needs 'nearest' or a rock id, then 'to x y'");
            }
            s.rock = words[1] == "nearest" ? -1 : static_cast<int>(*id);
            s.x = *x;
            s.y = *y;
            wanted = 5;
        } else if (word == "wait") {
            s.kind = StepKind::Wait;
            const auto t = words.size() > 1 ? number(words[1]) : std::nullopt;
            if (!t || !(*t > 0)) {
                return fail("wait needs seconds above 0");
            }
            s.seconds = *t;
            wanted = 2;
        } else if (word == "return") {
            s.kind = StepKind::Return;
        } else {
            return fail("unknown step '" + word + "'");
        }
        if (words.size() > wanted) {
            return fail("too many words");
        }
        steps.push_back(s);
    }
    if (steps.empty()) {
        error = name + ": no steps";
        return std::nullopt;
    }
    return steps;
}

/// What the mission hears, at each update.
struct MissionInput {
    double time = 0; // simulated s
    Odom odom;
    Pose3d pose;
    std::optional<CollectorState> collector;
    std::optional<Detour> detour;   // the collector's trip to a rock
    std::optional<double> command;  // a /mission_cmd that came in
    // Where the planners aim for a target (reachable_goal: beside a rock whose margin covers
    // it); empty until the terrain is known, then targets count as written.
    std::function<Vector2(Vector2)> reachable;
};

struct MissionOutput {
    std::optional<Goal> goal;      // when it changes
    std::optional<double> collect; // ask the collector: -1 the nearest rock, else its id
    std::optional<CarryRequest> carry; // ask the collector to carry a rock to a spot
    std::string say;               // a line to print, empty if nothing happened
};

/// Works through the steps in order (docs/design/missions.md). Time limits and waits count
/// only time spent running, not paused.
class Mission {
public:
    static constexpr double kReached = kHoldDistance + 0.1; // m: a drive_to is done
    static constexpr double kDriveBase = 30, kDrivePerMetre = 10; // s: a drive_to's limit
    static constexpr double kPickLimit = 120;                    // s
    static constexpr double kNoRock = 5;  // s: the collector still idle, it found no rock
    static constexpr double kTipping = 5; // s tilted to a standstill: call for help
    static constexpr double kNoCollector = 5; // s without /collector in a pick: it stopped

    explicit Mission(std::vector<MissionStep> steps) : steps_(std::move(steps)) {}

    MissionOutput step(const MissionInput& in) {
        MissionOutput out;
        in_ = &in;
        out_ = &out;
        dt_ = last_time_ ? in.time - *last_time_ : 0;
        last_time_ = in.time;
        if (!start_) {
            start_ = in.odom;
        }
        if (state_ == MissionState::Running && index_ >= 0) {
            elapsed_ += dt_;
        }
        if (index_ < 0) {
            begin(0);
        }
        if (in.command) {
            command(*in.command);
        }
        if (state_ == MissionState::Running) {
            check_tipping();
        }
        if (state_ == MissionState::Running) {
            progress();
        }
        return out;
    }

    [[nodiscard]] MissionStatus status(double time) const {
        MissionStatus s;
        s.time = time;
        s.step = state_ == MissionState::Done ? static_cast<int>(steps_.size()) : index_ + 1;
        s.steps = static_cast<int>(steps_.size());
        s.state = static_cast<int>(state_);
        s.reason = static_cast<int>(reason_);
        s.skipped = skipped_;
        s.no_rock = no_rock_;
        return s;
    }

private:
    [[nodiscard]] const MissionStep& current() const { return steps_[index_]; }

    void say(const std::string& line) {
        out_->say += out_->say.empty() ? line : "\n" + line;
    }

    [[nodiscard]] std::string step_label() const {
        char text[96];
        const MissionStep& s = current();
        const int n = index_ + 1, all = static_cast<int>(steps_.size());
        switch (s.kind) {
        case StepKind::DriveTo:
            std::snprintf(text, sizeof text, "step %d/%d: drive_to %.2f %.2f", n, all, s.x, s.y);
            break;
        case StepKind::Pick:
            if (s.rock < 0) {
                std::snprintf(text, sizeof text, "step %d/%d: pick nearest", n, all);
            } else {
                std::snprintf(text, sizeof text, "step %d/%d: pick %d", n, all, s.rock);
            }
            break;
        case StepKind::Wait:
            std::snprintf(text, sizeof text, "step %d/%d: wait %.1f s", n, all, s.seconds);
            break;
        case StepKind::Return:
            std::snprintf(text, sizeof text, "step %d/%d: return", n, all);
            break;
        case StepKind::Carry:
            if (s.rock < 0) {
                std::snprintf(text, sizeof text, "step %d/%d: carry nearest to %.2f %.2f", n, all,
                              s.x, s.y);
            } else {
                std::snprintf(text, sizeof text, "step %d/%d: carry %d to %.2f %.2f", n, all,
                              s.rock, s.x, s.y);
            }
            break;
        }
        return text;
    }

    /// A new goal, with a waypoint of its own: a path to the old one is not fresh for it.
    void send(double x, double y, int lap = 0) {
        if (goal_ && goal_->x == x && goal_->y == y && goal_->lap == lap) {
            return;
        }
        goal_ = Goal{x, y, next_waypoint_, lap};
        next_waypoint_ = (next_waypoint_ + 1) % kDetourWaypoint;
        out_->goal = goal_;
    }

    void hold() { send(in_->odom.x, in_->odom.y, state_ == MissionState::Done ? 1 : 0); }

    /// A pick or a carry: the collector does the work.
    [[nodiscard]] bool uses_collector() const {
        return current().kind == StepKind::Pick || current().kind == StepKind::Carry;
    }

    /// Where the current step drives to, if it drives.
    [[nodiscard]] std::optional<std::pair<double, double>> target() const {
        const MissionStep& s = current();
        if (s.kind == StepKind::DriveTo) {
            return std::pair{s.x, s.y};
        }
        if (s.kind == StepKind::Return) {
            return std::pair{start_->x, start_->y};
        }
        return std::nullopt;
    }

    void begin(int index) {
        index_ = index;
        elapsed_ = 0;
        idle_for_ = 0;
        if (index_ >= static_cast<int>(steps_.size())) {
            state_ = MissionState::Done;
            index_ = static_cast<int>(steps_.size()) - 1;
            say("mission done");
            hold();
            return;
        }
        from_ = {in_->odom.x, in_->odom.y};
        goal_.reset(); // each step aims anew: a pick or wait holds here, not at the last target
        say(step_label());
        if (uses_collector()) {
            const CollectorState c = in_->collector.value_or(CollectorState{});
            collected_ = c.collected;
            placed_ = c.placed;
            failed_ = c.failed;
            if (current().kind == StepKind::Pick) {
                out_->collect = current().rock;
            } else {
                out_->carry = CarryRequest{static_cast<double>(current().rock), current().x,
                                           current().y};
            }
        }
        aim();
    }

    /// The current step's goal: its target, the collector's trip, or here.
    void aim() {
        if (const auto t = target()) {
            send(t->first, t->second);
        } else if (uses_collector() && in_->detour && in_->detour->active != 0) {
            const Goal g = detour_goal(*in_->detour, 0);
            if (!goal_ || goal_->waypoint != g.waypoint || goal_->x != g.x || goal_->y != g.y) {
                goal_ = g;
                out_->goal = g;
            }
        } else if (!goal_ || goal_->waypoint >= kDetourWaypoint) {
            hold(); // no trip (yet, or any more): wait here
        }
    }

    void command(double c) {
        if (c == kMissionCmdPause && state_ == MissionState::Running) {
            state_ = MissionState::Paused;
            say("paused");
            hold();
        } else if (c == kMissionCmdResume && state_ == MissionState::Paused) {
            state_ = MissionState::Running;
            say("resumed");
            goal_.reset(); // aim again, even at the same place
            aim();
        } else if (c == kMissionCmdAbort &&
                   (state_ == MissionState::Running || state_ == MissionState::Paused)) {
            state_ = MissionState::Aborted;
            say("mission aborted");
            hold();
        }
    }

    void fail(MissionReason why, const char* text) {
        state_ = MissionState::Failed;
        reason_ = why;
        char line[96];
        std::snprintf(line, sizeof line, "mission failed at step %d: %s", index_ + 1, text);
        say(line);
        hold();
    }

    void skip(MissionReason why, const char* text) {
        reason_ = why;
        ++skipped_;
        no_rock_ += why == MissionReason::NoRock ? 1 : 0;
        char line[96];
        std::snprintf(line, sizeof line, "step %d skipped: %s", index_ + 1, text);
        say(line);
        begin(index_ + 1);
    }

    void check_tipping() {
        if (slow_down(in_->pose.roll, in_->pose.pitch) != 0) {
            tilted_since_.reset();
        } else if (!tilted_since_) {
            tilted_since_ = in_->time;
        } else if (in_->time - *tilted_since_ >= kTipping) {
            fail(MissionReason::Tipping, "tipping, needs help");
        }
    }

    void progress() {
        const MissionStep& s = current();
        if (const auto t = target()) {
            const Vector2 aim = in_->reachable ? in_->reachable(Vector2(t->first, t->second))
                                               : Vector2(t->first, t->second);
            const double d = std::hypot(aim.x() - in_->odom.x, aim.y() - in_->odom.y);
            const double limit = kDriveBase + kDrivePerMetre * std::hypot(t->first - from_.first,
                                                                          t->second - from_.second);
            if (d < kReached) {
                begin(index_ + 1);
            } else if (elapsed_ > limit) {
                fail(MissionReason::TimeLimit, "time limit");
            }
            return;
        }
        if (s.kind == StepKind::Wait) {
            if (elapsed_ >= s.seconds - 1e-9) {
                begin(index_ + 1);
            }
            return;
        }
        // pick, carry
        if (in_->collector && in_->time - in_->collector->time > kNoCollector) {
            skip(MissionReason::NoCollector, "the collector stopped"); // its trip with it
            return;
        }
        const CollectorState c = in_->collector.value_or(CollectorState{});
        if (s.kind == StepKind::Pick ? c.collected > collected_ : c.placed > placed_) {
            begin(index_ + 1);
            return;
        }
        if (c.failed > failed_) {
            skip(MissionReason::PickFailed, "the collector gave up");
            return;
        }
        idle_for_ = c.state == static_cast<int>(Step::Idle) ? idle_for_ + dt_ : 0;
        // A carry also drives the rock to its spot: 10 s more per metre from where it began.
        const double limit =
            kPickLimit + (s.kind == StepKind::Carry
                              ? kDrivePerMetre * std::hypot(s.x - from_.first, s.y - from_.second)
                              : 0);
        if (idle_for_ >= kNoRock) {
            skip(MissionReason::NoRock, "no rock");
        } else if (elapsed_ > limit) {
            fail(MissionReason::TimeLimit, "time limit");
        } else {
            aim();
        }
    }

    std::vector<MissionStep> steps_;
    int index_ = -1;
    MissionState state_ = MissionState::Running;
    MissionReason reason_ = MissionReason::None;
    std::optional<Odom> start_;
    std::pair<double, double> from_{0, 0};
    std::optional<double> last_time_;
    double dt_ = 0; // since the last update
    double elapsed_ = 0;  // running time in this step
    double idle_for_ = 0; // running time the collector has been idle in a pick
    int collected_ = 0, placed_ = 0, failed_ = 0;
    int skipped_ = 0;
    int no_rock_ = 0;
    std::optional<double> tilted_since_;
    std::optional<Goal> goal_;
    int next_waypoint_ = 0;
    const MissionInput* in_ = nullptr;
    MissionOutput* out_ = nullptr;
};
