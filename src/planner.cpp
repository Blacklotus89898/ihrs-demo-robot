// Sends the robot from corner to corner, crossing the room twice per lap. With --3d, sends
// the rover round its route on the hills, which the ridge cuts across. A /detour (from the
// collector) replaces the route's goal while it is active; then the route goes on.
// Usage: planner [laps] [--3d]   (laps default: until Ctrl+C)
#include <ihrs/core/log.hpp>
#include "link.hpp"
#include "planning.hpp"
#include "robot.hpp"
#include "terrain.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <optional>
#include <utility>

class Planner : public ihrs::core::Node {
public:
    Planner(ihrs::core::Executor& exec, ihrs::core::NodeHandle node, int laps, Route route,
            bool hills)
        : route_(std::move(route)), goal_(node, "/goal"),
          odom_(node, "/odom",
                [this, &exec, laps](const Odom& o) {
                    now_ = o.time;
                    if (detour_.active != 0 && now_ - detour_seen_ > kDetourTimeout) {
                        end_detour(); // its sender stopped sending: gone
                    }
                    if (detour_.active != 0 || !route_.advance(o, spot())) {
                        return; // on a detour the route waits
                    }
                    const Goal g = route_.goal();
                    goal_.publish(g);
                    ihrs::core::log::info("next: waypoint %d, laps done: %d", g.waypoint, g.lap);
                    if (laps > 0 && g.lap >= laps) {
                        exec.stop();
                    }
                }),
          detour_in_(node, "/detour", [this](const Detour& d) { on_detour(d); },
                     ihrs::ipc::Start::Latest) {
        if (hills) { // to know when the next corner is blocked, as the path planners do
            terrain_in_ = std::make_unique<Input<TerrainMap>>(
                node, "/terrain", [this](const TerrainMap& m) { terrain_ = terrain_of(m); },
                ihrs::ipc::Start::Latest);
        }
    }

    // Once is enough: readers that start later ask for the latest goal.
    void on_init() override { goal_.publish(route_.goal()); }

private:
    /// Where the path planners aim when the route's goal is inside a rock's margin; nothing
    /// when it is free or the terrain is not known yet.
    [[nodiscard]] std::optional<std::pair<double, double>> spot() const {
        if (!terrain_) {
            return std::nullopt;
        }
        const Goal g = route_.goal();
        const Vector2 s = reachable_goal(*terrain_, Vector2(g.x, g.y));
        if (s == Vector2(g.x, g.y)) {
            return std::nullopt;
        }
        return std::pair{s.x(), s.y()};
    }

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
            ihrs::core::log::info("detour to (%.2f, %.2f)", d.x, d.y);
        } else if (was_active) {
            end_detour();
            return;
        }
    }

    void end_detour() {
        detour_.active = 0;
        goal_.publish(route_.goal());
        ihrs::core::log::info("back on the route");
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
    std::unique_ptr<Input<TerrainMap>> terrain_in_;
    std::optional<Terrain> terrain_;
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
                    hills ? Route(route3d, 0.4) : Route(room), hills);
    run(exec, planner, 1);
}
