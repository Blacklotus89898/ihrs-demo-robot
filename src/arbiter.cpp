// Scores the planners' paths to the current goal and picks one, 20 times per second.
// Publishes it on /path and the scores on /decision; prints each change of mind.
#include "link.hpp"
#include "planning.hpp"

#include <cstdio>
#include <numbers>
#include <optional>

class Arbiter : public ihrs::core::Node {
public:
    explicit Arbiter(ihrs::core::NodeHandle node)
        : time_(node), path_(node, "/path"), decision_(node, "/decision"),
          goal_(node, "/goal", [this](const Goal& g) { goal_value_ = g; }, ihrs::ipc::Start::Latest),
          in_{{node, kPlannerTopics[kAStar], [this](const Path& p) { store(p); }},
              {node, kPlannerTopics[kPrm], [this](const Path& p) { store(p); }},
              {node, kPlannerTopics[kRrt], [this](const Path& p) { store(p); }},
              {node, kPlannerTopics[kRrtStar], [this](const Path& p) { store(p); }}} {}

    void on_update(double) override {
        if (!goal_value_) {
            return;
        }
        // Only paths to the current goal, planned in the last 3 simulated seconds, take part.
        const double now = time_.now();
        const Path* candidates[kPlanners] = {};
        Decision d;
        d.waypoint = goal_value_->waypoint;
        for (int i = 0; i < kPlanners; ++i) {
            const Path& p = latest_[i];
            if (p.count == 0 && p.compute_ms == 0) {
                continue; // nothing from this planner yet
            }
            if (p.waypoint != d.waypoint || now - p.time > 3.0 || now < p.time) {
                continue;
            }
            d.compute_ms[i] = p.compute_ms;
            if (p.count < 2) {
                continue; // it tried and found nothing
            }
            candidates[i] = &p;
            d.has_path[i] = 1;
            d.cost[i] = static_cast<float>(cost_of(p));
            d.length[i] = p.length;
            d.clearance[i] = p.clearance;
            d.turning[i] = p.turning;
            d.climb[i] = p.climb;
            d.steepest[i] = p.steepest;
            d.time = std::max(d.time, p.time);
        }
        d.winner = choose(candidates, winner_);
        decision_.publish(d);
        if (d.winner >= 0) {
            path_.publish(*candidates[d.winner]);
        }
        if (d.winner != winner_ || d.waypoint != waypoint_) {
            report(d);
        }
        winner_ = d.winner;
        waypoint_ = d.waypoint;
    }

private:
    void store(const Path& p) {
        if (p.planner >= 0 && p.planner < kPlanners) {
            latest_[p.planner] = p;
        }
    }

    static void report(const Decision& d) {
        std::printf("waypoint %d: ", d.waypoint);
        if (d.winner < 0) {
            std::printf("no path yet: the robot drives straight at the goal, the rover waits\n");
        } else {
            std::printf("following %s (cost %.2f)\n", kPlannerNames[d.winner], d.cost[d.winner]);
        }
        for (int i = 0; i < kPlanners; ++i) {
            if (d.has_path[i] != 0) {
                std::printf("  %-5s cost %5.2f = %.2f m, %.2f m clear, %4.1f rad of turns, %5.1f ms",
                            kPlannerNames[i], d.cost[i], d.length[i], d.clearance[i], d.turning[i],
                            d.compute_ms[i]);
                if (d.steepest[i] > 0) { // on the hills
                    std::printf(", %.2f m up, steepest %.0f deg", d.climb[i],
                                d.steepest[i] * 180 / std::numbers::pi);
                }
                std::printf("%s\n", i == d.winner ? "  <- chosen" : "");
            } else {
                std::printf("  %-5s no path\n", kPlannerNames[i]);
            }
        }
        std::fflush(stdout);
    }

    Path latest_[kPlanners]{};
    std::optional<Goal> goal_value_;
    int winner_ = -1;
    int waypoint_ = -1;
    SimTime time_;
    Output<Path> path_;
    Output<Decision> decision_;
    Input<Goal> goal_;
    Input<Path> in_[kPlanners];
};

int main() {
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    Arbiter arbiter(ctx.create_node("arbiter"));
    run(exec, arbiter, 20);
}
