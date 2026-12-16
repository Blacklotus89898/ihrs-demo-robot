// Sends the robot around a square.
// Usage: planner [laps]   (default: until Ctrl+C)
#include "link.hpp"
#include "robot.hpp"

#include <cstdlib>

class Planner : public ihrs::core::Node {
public:
    Planner(ihrs::core::Executor& exec, ihrs::core::NodeHandle node, int laps)
        : goal_(node, "/goal"), odom_(exec, node, "/odom", [this, &exec, laps](const Odom& o) {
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

    // A late subscriber does not get the last goal, so repeat it every second.
    void on_update(double) override { goal_.publish(route_.goal()); }

private:
    Route route_{{{2, 0}, {2, 2}, {0, 2}, {0, 0}}};
    Output<Goal> goal_;
    Input<Odom> odom_;
};

int main(int argc, char** argv) {
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    Planner planner(exec, ctx.create_node("planner"), argc > 1 ? std::atoi(argv[1]) : 0);
    run(exec, planner, 1);
}
