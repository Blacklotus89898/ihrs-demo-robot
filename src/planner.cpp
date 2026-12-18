// Sends the robot from corner to corner, crossing the room twice per lap. With --3d, sends
// the rover round its route on the hills, which the ridge cuts across. A /detour (from the
// collector) replaces the route's goal while it is active; then the route goes on.
// Usage: planner [laps] [--3d]   (laps default: until Ctrl+C)
#include "link.hpp"
#include "robot.hpp"
#include "terrain.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>

class Planner : public ihrs::core::Node {
public:
    Planner(ihrs::core::Executor& exec, ihrs::core::NodeHandle node, int laps, Route route)
        : route_(std::move(route)), goal_(node, "/goal"),
          odom_(node, "/odom",
                [this, &exec, laps](const Odom& o) {
                    now_ = o.time;
                    if (detour_.active != 0 && now_ - detour_seen_ > kDetourTimeout) {
                        end_detour(); // its sender stopped sending: gone
                    }
                    if (detour_.active != 0 || !route_.advance(o)) {
                        return; // on a detour the route waits
                    }
                    const Goal g = route_.goal();
                    goal_.publish(g);
                    std::cout << "next: waypoint " << g.waypoint << ", laps done: " << g.lap
                              << std::endl;
                    if (laps > 0 && g.lap >= laps) {
                        exec.stop();
                    }
                }),
          detour_in_(node, "/detour", [this](const Detour& d) { on_detour(d); },
                     ihrs::ipc::Start::Latest) {}

    // Once is enough: readers that start later ask for the latest goal.
    void on_init() override { goal_.publish(route_.goal()); }

private:
    /// A side trip: its goal while active, the route's again when it ends.
    void on_detour(const Detour& d) {
        detour_seen_ = now_;
        const bool same = d.active == detour_.active && d.id == detour_.id &&
                          d.x == detour_.x && d.y == detour_.y;
        if (same) {
            return;
        }
        const bool was_active = detour_.active != 0;
        detour_ = d;
        if (d.active != 0) {
            goal_.publish(detour_goal(d, route_.goal().lap));
            std::printf("planner: detour to (%.2f, %.2f)\n", d.x, d.y);
        } else if (was_active) {
            end_detour();
            return;
        }
        std::fflush(stdout);
    }

    void end_detour() {
        detour_.active = 0;
        goal_.publish(route_.goal());
        std::printf("planner: back on the route\n");
        std::fflush(stdout);
    }

    // A detour's sender sends it at each update; one not heard of in this long has stopped.
    static constexpr double kDetourTimeout = 2.0; // simulated s
    double now_ = 0;
    double detour_seen_ = 0;

    Route route_;
    Detour detour_{};
    Output<Goal> goal_;
    Input<Odom> odom_;
    Input<Detour> detour_in_;
};

int main(int argc, char** argv) {
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    int laps = 0;
    bool hills = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--3d") == 0) {
            hills = true;
        } else {
            laps = std::atoi(argv[i]);
        }
    }
    // In the room the diagonals pass through the pillar in the middle: the path planners go
    // around. On the hills the first leg crosses the ridge: they go around its end.
    std::vector<std::pair<double, double>> room{{2, 0}, {0, 2}, {2, 2}, {0, 0}};
    std::vector<std::pair<double, double>> route3d;
    for (const auto& p : kTerrainRoute) {
        route3d.emplace_back(p[0], p[1]);
    }
    Planner planner(exec, ctx.create_node("planner"), laps,
                    hills ? Route(route3d, 0.4) : Route(room));
    run(exec, planner, 1);
}
