// Scores the planners' paths to the current goal and picks one, 5 times per second.
// Publishes it on /path and the scores on /decision; prints each change of mind.
#include "link.hpp"
#include "planning.hpp"

#include <chrono>
#include <cstdio>
#include <optional>

class Arbiter : public ihrs::core::Node {
public:
    explicit Arbiter(ihrs::core::NodeHandle node)
        : path_(node, "/path"), decision_(node, "/decision"),
          goal_(node, "/goal", [this](const Goal& g) { goal_value_ = g; }, ihrs::ipc::Start::Latest),
          in_{{node, kPlannerTopics[kAStar], [this](const Path& p) { store(p); }},
              {node, kPlannerTopics[kPrm], [this](const Path& p) { store(p); }},
              {node, kPlannerTopics[kRrt], [this](const Path& p) { store(p); }},
              {node, kPlannerTopics[kRrtStar], [this](const Path& p) { store(p); }}} {}

    void on_update(double) override {
        if (!goal_value_) {
            return;
        }
        // Only fresh paths to the current goal take part.
        const auto now = std::chrono::steady_clock::now();
        const Path* candidates[kPlanners] = {};
        Decision d;
        d.waypoint = goal_value_->waypoint;
        for (int i = 0; i < kPlanners; ++i) {
            const Path& p = latest_[i];
            if (p.waypoint != d.waypoint || now - received_[i] > std::chrono::seconds(3)) {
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
            received_[p.planner] = std::chrono::steady_clock::now();
        }
    }

    static void report(const Decision& d) {
        std::printf("waypoint %d: ", d.waypoint);
        if (d.winner < 0) {
            std::printf("no path yet, driving straight at the goal\n");
        } else {
            std::printf("following %s (cost %.2f)\n", kPlannerNames[d.winner], d.cost[d.winner]);
        }
        for (int i = 0; i < kPlanners; ++i) {
            if (d.has_path[i] != 0) {
                std::printf("  %-5s cost %5.2f = %.2f m, %.2f m clear, %4.1f rad of turns, %5.1f ms%s\n",
                            kPlannerNames[i], d.cost[i], d.length[i], d.clearance[i], d.turning[i],
                            d.compute_ms[i], i == d.winner ? "  <- chosen" : "");
            } else {
                std::printf("  %-5s no path\n", kPlannerNames[i]);
            }
        }
        std::fflush(stdout);
    }

    Path latest_[kPlanners]{};
    std::chrono::steady_clock::time_point received_[kPlanners]{};
    std::optional<Goal> goal_value_;
    int winner_ = -1;
    int waypoint_ = -1;
    Output<Path> path_;
    Output<Decision> decision_;
    Input<Goal> goal_;
    Input<Path> in_[kPlanners];
};

int main() {
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    Arbiter arbiter(ctx.create_node("arbiter"));
    run(exec, arbiter, 5);
}
