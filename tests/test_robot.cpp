#include "../src/mapping.hpp"
#include "../src/robot.hpp"
#include "../src/world.hpp"

#include <cmath>
#include <cstdio>
#include <numbers>
#include <cstdlib>

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::fprintf(stderr, "%s:%d: failed: %s\n", __FILE__, __LINE__, #cond);                \
            std::exit(1);                                                                          \
        }                                                                                          \
    } while (false)

static Odom run(Odom s, Twist cmd, double seconds) {
    for (int i = 0; i < seconds * 200; ++i) {
        s = step(s, cmd, 0.005);
    }
    return s;
}

int main() {
    const Odom straight = run({}, {0.5, 0}, 4);
    CHECK(straight.x > 1.9 && straight.x < 2.0); // a bit less than 2 m: motor lag
    CHECK(std::abs(straight.y) < 1e-9);

    const Odom spin = run({}, {0, 1}, 2);
    CHECK(std::abs(spin.x) < 1e-9 && spin.theta > 1.8 && spin.theta < 2.0);

    CHECK(run({}, {50, 0}, 2).speed <= kMaxWheelSpeed); // cannot exceed the motors

    // Behind the robot: turn first, do not drive away from the goal.
    const Twist behind = drive_to({-1, 0.1, 0, 0}, {});
    CHECK(behind.speed == 0 && behind.turn_rate > 0);

    // The whole loop without messaging: two laps, all waypoints.
    Route route({{2, 0}, {2, 2}, {0, 2}, {0, 0}});
    Odom s;
    while (route.goal().lap < 2 && s.time < 60) {
        s = step(s, drive_to(route.goal(), s), 0.005);
        route.advance(s);
    }
    CHECK(route.goal().lap == 2);

    // The keyboard wins while it keeps sending; then the controller; then nothing.
    CHECK(pick_source(0.01, 0.01) == Source::Teleop);
    CHECK(pick_source(0.01, 0.6) == Source::Auto);
    CHECK(pick_source(0.01, -1) == Source::Auto);
    CHECK(pick_source(0.4, 0.6) == Source::None);
    CHECK(pick_source(-1, -1) == Source::None);
    std::printf("two laps in %.1f s\n", s.time);

    // The lidar against known geometry: room walls at -0.8 and 2.8, pillar at (1, 1).
    const World world = demo_world();
    const double pi = std::numbers::pi;
    CHECK(std::abs(cast_ray(world, 0, 0, pi, 9) - 0.8) < 1e-9);           // left wall
    CHECK(std::abs(cast_ray(world, 0, 1, 0, 9) - 0.65) < 1e-9);           // pillar's edge
    CHECK(std::abs(cast_ray(world, 2, 0, -pi / 2, 9) - 0.8) < 1e-9);      // below, past the crate
    CHECK(std::abs(cast_ray(world, 1, 0, -pi / 2, 9) - 0.4) < 1e-9);      // onto the crate
    CHECK(cast_ray(world, 0, 0, 0, 0.5) == 0.5);                          // nothing within 0.5 m
    CHECK(cast_ray(world, 1, 1, 0, 9) == 0);                              // inside the pillar

    // Mapping without messaging: scan from along the route, then read the map.
    OccupancyGrid grid = make_grid();
    route = Route({{2, 0}, {2, 2}, {0, 2}, {0, 0}});
    s = Odom{};
    for (int i = 0; route.goal().lap < 1 && s.time < 60; ++i) {
        s = step(s, drive_to(route.goal(), s), 0.005);
        route.advance(s);
        if (i % 20 == 0) {
            Scan scan{s.time, s.x, s.y, s.theta, {}};
            for (int b = 0; b < kBeams; ++b) {
                scan.range[b] = static_cast<float>(
                    cast_ray(world, s.x, s.y, s.theta + b * 2 * pi / kBeams, kLidarRange));
            }
            add_scan(grid, scan);
        }
    }
    const Map map = to_map(grid, s.time);
    const auto occupied = [&](double x, double y) {
        const auto c = cell_at(map, x, y);
        return c != kUnknown && c > 50;
    };
    const auto free_cell = [&](double x, double y) {
        const auto c = cell_at(map, x, y);
        return c != kUnknown && c < 50;
    };
    CHECK(occupied(-0.79, 1.0) && occupied(2.79, 1.0)); // the room's walls
    CHECK(occupied(1.0, -0.79) && occupied(1.0, 2.79));
    CHECK(occupied(0.66, 1.0));                         // the pillar's edge
    CHECK(free_cell(1.0, 0.0) && free_cell(2.0, 1.0));  // the route
    CHECK(cell_at(map, 1.0, 1.0) == kUnknown);          // inside the pillar: never seen
    CHECK(cell_at(map, 3.5, 3.5) == kUnknown);          // outside the map
    std::printf("map ok\n");
}
