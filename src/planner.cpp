// Sends the robot from corner to corner, crossing the room twice per lap.
// Usage: planner [laps]   (default: until Ctrl+C)
#include "link.hpp"
#include "robot.hpp"

#include <cstdlib>

class Planner : public ihrs::core::Node {
public:
    Planner(ihrs::core::Executor& exec, ihrs::core::NodeHandle node, int laps)
        : goal_(node, "/goal"), odom_(node, "/odom", [this, &exec, laps](const Odom& o) {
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
    // The diagonals pass through the pillar in the middle: the path planners go around.
    Route route_{{{2, 0}, {0, 2}, {2, 2}, {0, 0}}};
    Output<Goal> goal_;
    Input<Odom> odom_;
};

int main(int argc, char** argv) {
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    Planner planner(exec, ctx.create_node("planner"), argc > 1 ? std::atoi(argv[1]) : 0);
    run(exec, planner, 1);
}
