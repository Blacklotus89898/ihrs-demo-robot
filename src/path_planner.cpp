// Plans a path from the robot to its goal on the map, with one planner, every simulated
// second and whenever the goal changes. Publishes it with its length, clearance, turning and the time
// it took. With --3d it plans for the rover on the hills, on /terrain instead of /map.
// Usage: path_planner astar|prm|rrt|rrtstar [--3d]
#include "link.hpp"
#include "planning.hpp"

#include <chrono>
#include <cstring>
#include <memory>
#include <optional>

class PathPlanner : public ihrs::core::Node {
public:
    PathPlanner(ihrs::core::NodeHandle node, PlannerId id, bool hills)
        : id_(id), tune_(hills ? kHillsTuning : kRoomTuning), path_(node, kPlannerTopics[id]),
          odom_(node, "/odom", [this](const Odom& o) { where_ = o; }),
          goal_(node, "/goal", [this](const Goal& g) { goal_value_ = g; },
                ihrs::ipc::Start::Latest) {
        // One map or the other: a planner on the hills does not read the room's /map.
        if (hills) {
            terrain_in_ = std::make_unique<Input<TerrainMap>>(
                node, "/terrain", [this](const TerrainMap& m) { terrain_ = terrain_of(m); },
                ihrs::ipc::Start::Latest);
        } else {
            map_in_ = std::make_unique<Input<Map>>(
                node, "/map", [this](const Map& m) { terrain_ = terrain_of(m); },
                ihrs::ipc::Start::Latest);
        }
    }

    void on_update(double) override {
        if (!where_ || !goal_value_ || !terrain_) {
            return;
        }
        // Odometry time is simulated time: this keeps up when the simulator runs faster.
        if (goal_value_->waypoint == planned_for_ && where_->time - last_ < 1.0 &&
            where_->time >= last_) {
            return;
        }
        last_ = where_->time;
        planned_for_ = goal_value_->waypoint;
        const Terrain& terrain = *terrain_;
        const Vector2 start(where_->x, where_->y);
        // A goal inside a rock's margin: the nearest spot the rover can stand on instead.
        const Vector2 goal = reachable_goal(terrain, Vector2(goal_value_->x, goal_value_->y));
        const auto began = std::chrono::steady_clock::now();
        const auto path = run_planner(id_, terrain, start, goal, ++seed_, tune_);
        const double ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began)
                .count();
        path_.publish(to_message(id_, goal_value_->waypoint, where_->time, path, ms, terrain));
    }

private:
    PlannerId id_;
    Tuning tune_;
    std::uint32_t seed_ = 0;
    int planned_for_ = -1;
    double last_ = 0; // simulated s of the last plan
    std::optional<Odom> where_;
    std::optional<Goal> goal_value_;
    std::optional<Terrain> terrain_; // the latest map, ready to plan on
    Output<Path> path_;
    Input<Odom> odom_;
    Input<Goal> goal_;
    std::unique_ptr<Input<Map>> map_in_;
    std::unique_ptr<Input<TerrainMap>> terrain_in_;
};

int main(int argc, char** argv) {
    static constexpr const char* kArgs[kPlanners] = {"astar", "prm", "rrt", "rrtstar"};
    int id = -1;
    const bool hills = argc == 3 && std::strcmp(argv[2], "--3d") == 0;
    for (int i = 0; i < kPlanners && (argc == 2 || hills); ++i) {
        if (std::strcmp(argv[1], kArgs[i]) == 0) {
            id = i;
        }
    }
    if (id < 0) {
        std::cerr << "usage: path_planner astar|prm|rrt|rrtstar [--3d]\n";
        return 2;
    }
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    PathPlanner planner(ctx.create_node(std::string("path_") + kArgs[id]),
                        static_cast<PlannerId>(id), hills);
    run(exec, planner, 50); // checks often, plans once per simulated second
}
