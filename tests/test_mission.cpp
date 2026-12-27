// Missions without processes: the file (parse_mission) and the steps (Mission).
#include "../src/mission.hpp"

#include <cmath>
#include <numbers>
#include <vector>
#include <cstdio>
#include <cstdlib>
#include <string>

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::fprintf(stderr, "%s:%d: failed: %s\n", __FILE__, __LINE__, #cond);                \
            std::exit(1);                                                                          \
        }                                                                                          \
    } while (false)

static void parse_ok() {
    std::string error;
    const auto steps = parse_mission("# a tour\n\ndrive_to 6 0.5\t# the corner\r\n"
                                     "pick nearest\npick 3\n  wait 2.5\nreturn",
                                     "m", error);
    CHECK(steps.has_value() && error.empty());
    CHECK(steps->size() == 5);
    const auto& s = *steps;
    CHECK(s[0].kind == StepKind::DriveTo && s[0].x == 6 && s[0].y == 0.5 && s[0].line == 3);
    CHECK(s[1].kind == StepKind::Pick && s[1].rock == -1 && s[1].line == 4);
    CHECK(s[2].kind == StepKind::Pick && s[2].rock == 3);
    CHECK(s[3].kind == StepKind::Wait && s[3].seconds == 2.5 && s[3].line == 6);
    CHECK(s[4].kind == StepKind::Return && s[4].line == 7);
    CHECK(std::string(step_text(StepKind::DriveTo)) == "drive_to");
    CHECK(std::string(step_text(StepKind::Return)) == "return");
}

static void parse_fails(const std::string& text, const std::string& message) {
    std::string error;
    const bool none = !parse_mission(text, "m", error).has_value();
    if (!none || error != message) {
        std::fprintf(stderr, "for '%s': got '%s', want '%s'\n", text.c_str(), error.c_str(),
                     message.c_str());
        std::exit(1);
    }
}

/// A mission and a rover to feed it: each tick() moves time on by 0.05 s.
struct Run {
    explicit Run(const std::string& text) : mission(steps_of(text)) {}
    static std::vector<MissionStep> steps_of(const std::string& text) {
        std::string error;
        return *parse_mission(text, "t", error);
    }
    MissionOutput tick() {
        in.time += 0.05;
        in.odom.time = in.time;
        if (in.collector && collector_alive) {
            in.collector->time = in.time; // a live collector stamps each state it sends
        }
        MissionOutput out = mission.step(in);
        in.command.reset();
        if (out.goal) {
            goal = *out.goal;
        }
        if (out.collect) {
            collects.push_back(*out.collect);
        }
        if (out.carry) {
            carries.push_back(*out.carry);
        }
        return out;
    }
    void for_seconds(double s) {
        for (int i = 0; i < std::lround(s / 0.05); ++i) {
            tick();
        }
    }
    void at(double x, double y) {
        in.odom.x = x;
        in.odom.y = y;
    }
    [[nodiscard]] MissionState state() const {
        return static_cast<MissionState>(mission.status(in.time).state);
    }
    [[nodiscard]] int step() const { return mission.status(in.time).step; }
    [[nodiscard]] MissionReason reason() const {
        return static_cast<MissionReason>(mission.status(in.time).reason);
    }
    Mission mission;
    MissionInput in{};
    Goal goal{};
    std::vector<double> collects;
    std::vector<CarryRequest> carries;
    bool collector_alive = true;
};

static CollectorState collector(Step step, int collected, int failed) {
    CollectorState c;
    c.state = static_cast<int>(step);
    c.collected = collected;
    c.failed = failed;
    return c;
}

static void parse_carry() {
    std::string error;
    const auto steps = parse_mission("carry nearest to 2 0\ncarry 3 to -1.5 4\n", "m", error);
    CHECK(steps && steps->size() == 2);
    const auto& s = *steps;
    CHECK(s[0].kind == StepKind::Carry && s[0].rock == -1 && s[0].x == 2 && s[0].y == 0);
    CHECK(s[1].kind == StepKind::Carry && s[1].rock == 3 && s[1].x == -1.5 && s[1].y == 4);
    CHECK(std::string(step_text(StepKind::Carry)) == "carry");
}

static CollectorState placed(Step step, int placed_count, int failed) {
    CollectorState c = collector(step, 0, failed);
    c.placed = placed_count;
    return c;
}

/// A carry asks the collector once, follows its trip, and is done when one more is placed.
static void carry_done() {
    Run r("carry nearest to 2 0\nwait 1\n");
    r.in.collector = placed(Step::Idle, 1, 0);
    r.tick();
    CHECK(r.carries.size() == 1 && r.carries[0].rock == -1);
    CHECK(r.carries[0].x == 2 && r.carries[0].y == 0 && r.collects.empty());
    r.in.collector = placed(Step::Carry, 1, 0);
    r.in.detour = Detour{1.5, 0, 9, 1};
    r.tick();
    CHECK(r.goal.waypoint == kDetourWaypoint + 9 && r.step() == 1);
    r.in.collector = placed(Step::Stow, 1, 0);
    r.tick();
    CHECK(r.step() == 1); // not yet: still 1 placed
    r.in.collector = placed(Step::Idle, 2, 0);
    r.in.detour = Detour{1.5, 0, 9, 0};
    r.tick();
    CHECK(r.step() == 2 && r.carries.size() == 1);
}

static void carry_failed() {
    Run r("carry 4 to 2 0\nwait 1\n");
    r.in.collector = placed(Step::Approach, 0, 0);
    r.tick();
    r.in.collector = placed(Step::Idle, 0, 1); // dropped on the way: skip, go on
    r.tick();
    CHECK(r.step() == 2 && r.reason() == MissionReason::PickFailed);
    CHECK(r.mission.status(r.in.time).skipped == 1 && r.state() == MissionState::Running);
}

/// 120 s plus 10 s per metre from where the step began to the spot (5 m: 170 s).
static void carry_time_limit() {
    Run r("carry nearest to 3 4\n");
    r.in.collector = placed(Step::Carry, 0, 0);
    r.tick();
    r.for_seconds(169);
    CHECK(r.state() == MissionState::Running);
    r.for_seconds(1.1);
    CHECK(r.state() == MissionState::Failed && r.reason() == MissionReason::TimeLimit);
}

static void drive_and_return() {
    Run r("drive_to 6 0\nreturn\n");
    r.at(1, 1);
    r.tick();
    CHECK(r.goal.x == 6 && r.goal.y == 0 && r.goal.lap == 0 && r.goal.waypoint < 1000);
    CHECK(r.step() == 1 && r.state() == MissionState::Running);
    r.at(5.9, 0.1); // within 0.25 m: next step, back to the first place seen
    r.tick();
    CHECK(r.step() == 2 && r.goal.x == 1 && r.goal.y == 1);
    r.at(1, 1.1);
    r.tick();
    CHECK(r.state() == MissionState::Done && r.goal.lap == 1);
}

static void drive_time_limit() {
    Run r("drive_to 3 4\n"); // 5 m: 30 + 50 s
    r.tick();
    r.for_seconds(79);
    CHECK(r.state() == MissionState::Running);
    r.for_seconds(1.1);
    CHECK(r.state() == MissionState::Failed && r.reason() == MissionReason::TimeLimit);
}

static void pick_done_and_skipped() {
    Run r("pick nearest\npick 4\nwait 1\n");
    r.in.collector = collector(Step::Approach, 3, 1); // busy already: counts from here
    r.tick();
    CHECK(r.collects.size() == 1 && r.collects[0] == -1);
    r.in.detour = Detour{2, 3, 7, 1};
    r.tick();
    CHECK(r.goal.x == 2 && r.goal.y == 3 && r.goal.waypoint == kDetourWaypoint + 7);
    r.in.collector = collector(Step::Stow, 4, 1); // one more in the bin
    r.in.detour = Detour{2, 3, 7, 0};
    r.tick();
    CHECK(r.step() == 2 && r.collects.size() == 2 && r.collects[1] == 4);
    r.tick();
    r.in.collector = collector(Step::Idle, 4, 2); // gave up on rock 4: skip, go on
    r.tick();
    CHECK(r.step() == 3 && r.reason() == MissionReason::PickFailed);
    CHECK(r.mission.status(r.in.time).skipped == 1);
    CHECK(r.state() == MissionState::Running);
}

static void pick_no_rock() {
    Run r("pick nearest\nwait 1\n");
    r.in.collector = collector(Step::Idle, 0, 0);
    r.tick();
    r.for_seconds(4.9);
    CHECK(r.step() == 1);
    r.for_seconds(0.2);
    CHECK(r.step() == 2 && r.reason() == MissionReason::NoRock);
    CHECK(r.mission.status(r.in.time).no_rock == 1);
}

static void wait_with_pause() {
    Run r("wait 2\n");
    r.at(1, 2);
    r.tick();
    CHECK(r.goal.x == 1 && r.goal.y == 2);
    r.for_seconds(0.95); // 1 s waited
    r.in.command = kMissionCmdPause;
    r.tick();
    CHECK(r.state() == MissionState::Paused);
    r.for_seconds(5);
    CHECK(r.state() == MissionState::Paused);
    r.in.command = kMissionCmdResume;
    r.tick();
    r.for_seconds(0.8);
    CHECK(r.state() == MissionState::Running);
    r.for_seconds(0.3);
    CHECK(r.state() == MissionState::Done);
}

static void pause_holds_then_resumes() {
    Run r("drive_to 6 0\n");
    r.tick();
    const int first = r.goal.waypoint;
    r.at(2, 0);
    r.in.command = kMissionCmdPause;
    r.tick();
    CHECK(r.goal.x == 2 && r.goal.y == 0 && r.goal.waypoint != first); // holds where it is
    r.in.command = kMissionCmdResume;
    r.tick();
    CHECK(r.goal.x == 6 && r.goal.y == 0);
}

static void tipping_fails() {
    Run r("drive_to 6 0\n");
    r.in.pose.roll = 31 * std::numbers::pi / 180;
    r.tick();
    r.for_seconds(4.9);
    CHECK(r.state() == MissionState::Running);
    r.for_seconds(0.2);
    CHECK(r.state() == MissionState::Failed && r.reason() == MissionReason::Tipping);
}

static void abort_mid_pick() {
    Run r("pick nearest\n");
    r.at(1, 1);
    r.in.collector = collector(Step::Approach, 0, 0);
    r.in.detour = Detour{4, 4, 2, 1};
    r.tick();
    r.tick();
    CHECK(r.goal.x == 4);
    r.in.command = kMissionCmdAbort;
    r.tick();
    CHECK(r.state() == MissionState::Aborted && r.goal.x == 1 && r.goal.y == 1);
    r.in.detour = Detour{5, 5, 3, 1}; // a new trip is not followed
    r.tick();
    CHECK(r.goal.x == 1 && r.state() == MissionState::Aborted);
}

static void pick_after_drive_holds() {
    Run r("drive_to 2 0\npick nearest\n");
    r.in.collector = collector(Step::Idle, 0, 0);
    r.tick();
    r.at(2, 0.05);
    r.tick(); // at the corner: the pick waits here for the collector's trip
    CHECK(r.step() == 2 && r.goal.x == 2 && r.goal.y == 0.05);
}

static void drive_into_margin() {
    // (6, 0) lies in a rock's margin: the planners aim at (5.4, 0), and so is it reached.
    Run r("drive_to 6 0\nwait 1\n");
    r.in.reachable = [](Vector2 p) { return p.x() == 6 ? Vector2(5.4, 0) : p; };
    r.tick();
    CHECK(r.goal.x == 6 && r.goal.y == 0); // the goal as written: the planners move it
    r.at(5.35, 0);
    r.tick();
    CHECK(r.step() == 2);
    Run plain("drive_to 6 0\nwait 1\n"); // no terrain known yet: the target as written
    plain.tick();
    plain.at(5.35, 0);
    plain.tick();
    CHECK(plain.step() == 1);
}

static void pick_collector_gone() {
    Run r("pick nearest\nwait 1\n");
    r.at(1, 1);
    r.in.detour = Detour{4, 4, 2, 1};
    r.in.collector = collector(Step::Approach, 0, 0);
    r.for_seconds(1); // heard, on its way to the rock
    CHECK(r.goal.x == 4 && r.step() == 1);
    r.collector_alive = false;
    r.for_seconds(4.9); // silent, its last detour still there
    CHECK(r.step() == 1);
    r.for_seconds(0.2);
    CHECK(r.step() == 2 && r.reason() == MissionReason::NoCollector);
    CHECK(r.goal.x == 1 && r.goal.y == 1); // holds; the old trip is not followed
    CHECK(r.mission.status(r.in.time).no_rock == 0 && r.mission.status(r.in.time).skipped == 1);
}

int main() {
    parse_ok();
    parse_carry();
    carry_done();
    carry_failed();
    carry_time_limit();
    pick_collector_gone();
    drive_into_margin();
    pick_after_drive_holds();
    drive_and_return();
    drive_time_limit();
    pick_done_and_skipped();
    pick_no_rock();
    wait_with_pause();
    pause_holds_then_resumes();
    tipping_fails();
    abort_mid_pick();
    parse_fails("wait 1\nfly 2\n", "m:2: unknown step 'fly'");
    parse_fails("drive_to 6\n", "m:1: drive_to needs x y");
    parse_fails("drive_to 6 x\n", "m:1: drive_to needs x y");
    parse_fails("wait 0\n", "m:1: wait needs seconds above 0");
    parse_fails("wait nan\n", "m:1: wait needs seconds above 0");
    parse_fails("pick\n", "m:1: pick needs 'nearest' or a rock id");
    parse_fails("pick -2\n", "m:1: pick needs 'nearest' or a rock id");
    parse_fails("return now\n", "m:1: too many words");
    parse_fails("drive_to 1 2 3\n", "m:1: too many words");
    parse_fails("# nothing\n\n", "m: no steps");
    const std::string carry_needs = "m:1: carry needs 'nearest' or a rock id, then 'to x y'";
    parse_fails("carry\n", carry_needs);
    parse_fails("carry nearest 2 0\n", carry_needs);
    parse_fails("carry nearest to 2\n", carry_needs);
    parse_fails("carry -1 to 2 0\n", carry_needs);
    parse_fails("carry 1 to 2 0 9\n", "m:1: too many words");
    std::printf("mission ok\n");
}
