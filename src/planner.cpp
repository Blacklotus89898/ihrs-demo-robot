// Sends the robot from corner to corner, crossing the room twice per lap. With --3d, sends
// the rover round its route on the hills, which the ridge cuts across.
// Usage: planner [laps] [--3d]   (laps default: until Ctrl+C)
#include "link.hpp"
#include "robot.hpp"
#include "terrain.hpp"

#include <cstdlib>
#include <cstring>

class Planner : public ihrs::core::Node {
public:
    Planner(ihrs::core::Executor& exec, ihrs::core::NodeHandle node, int laps, Route route)
        : route_(std::move(route)), goal_(node, "/goal"), odom_(node, "/odom", [this, &exec, laps](const Odom& o) {
              if (!route_.advance(o)) {
                  return;
              }
              const Goal g = route_.goal();
              goal_.publish(g);
              std::cout << "next: waypoint " << g.waypoint << ", laps done: " << g.lap << std::endl;
              if (laps > 0 && g.lap >= laps) {
                  exec.stop();
              }
          }) {}

    // Once is enough: readers that start later ask for the latest goal.
    void on_init() override { goal_.publish(route_.goal()); }

private:
    Route route_;
    Output<Goal> goal_;
    Input<Odom> odom_;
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
