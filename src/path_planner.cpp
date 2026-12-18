// Plans a path from the robot to its goal on the map, with one planner, every simulated
// second and whenever the goal changes. Publishes it with its length, clearance, turning and the time
// it took. Usage: path_planner astar|prm|rrt|rrtstar
#include "link.hpp"
#include "planning.hpp"

#include <chrono>
#include <cstring>
#include <optional>

class PathPlanner : public ihrs::core::Node {
public:
    PathPlanner(ihrs::core::NodeHandle node, PlannerId id)
        : id_(id), path_(node, kPlannerTopics[id]),
          odom_(node, "/odom", [this](const Odom& o) { where_ = o; }),
          goal_(node, "/goal", [this](const Goal& g) { goal_value_ = g; }, ihrs::ipc::Start::Latest),
          map_(node, "/map", [this](const Map& m) { map_value_ = m; }, ihrs::ipc::Start::Latest) {}

    void on_update(double) override {
        if (!where_ || !goal_value_ || !map_value_) {
            return;
        }
        // Odometry time is simulated time: this keeps up when the simulator runs faster.
        if (goal_value_->waypoint == planned_for_ && where_->time - last_ < 1.0 &&
            where_->time >= last_) {
            return;
        }
        last_ = where_->time;
        planned_for_ = goal_value_->waypoint;
        const Terrain terrain = terrain_of(*map_value_);
        const Vector2 start(where_->x, where_->y);
        const Vector2 goal(goal_value_->x, goal_value_->y);
        const auto began = std::chrono::steady_clock::now();
        const auto path = run_planner(id_, terrain, start, goal, ++seed_);
        const double ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began)
                .count();
        path_.publish(to_message(id_, goal_value_->waypoint, where_->time, path, ms, terrain));
    }

private:
    PlannerId id_;
    std::uint32_t seed_ = 0;
    int planned_for_ = -1;
    double last_ = 0; // simulated s of the last plan
    std::optional<Odom> where_;
    std::optional<Goal> goal_value_;
    std::optional<Map> map_value_;
    Output<Path> path_;
    Input<Odom> odom_;
    Input<Goal> goal_;
    Input<Map> map_;
};

int main(int argc, char** argv) {
    static constexpr const char* kArgs[kPlanners] = {"astar", "prm", "rrt", "rrtstar"};
    int id = -1;
    for (int i = 0; i < kPlanners && argc == 2; ++i) {
        if (std::strcmp(argv[1], kArgs[i]) == 0) {
            id = i;
        }
    }
    if (id < 0) {
        std::cerr << "usage: path_planner astar|prm|rrt|rrtstar\n";
        return 2;
    }
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    PathPlanner planner(ctx.create_node(std::string("path_") + kArgs[id]),
                        static_cast<PlannerId>(id));
    run(exec, planner, 50); // checks often, plans once per simulated second
}
