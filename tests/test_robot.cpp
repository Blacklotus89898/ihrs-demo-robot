#include "../src/mapping.hpp"
#include "../src/planning.hpp"
#include "../src/robot.hpp"
#include "../src/world.hpp"
#include "../src/lidar3d.hpp"
#include "../src/terrain.hpp"
#include "../src/terrain_mapping.hpp"
#include "../src/terrain_colors.hpp"
#include "../src/arm.hpp"
#include "../src/collector.hpp"
#include "../src/rock_detection.hpp"
#include "../src/scenario.hpp"
#include "../src/rl_observation.hpp"
#include "../src/mlp.hpp"
#include "../src/mission.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include <array>
#include <limits>
#include <stdexcept>
#include <string>
#include <memory>
#include <cmath>
#include <vector>
#include <cstdio>
#include <numbers>
#include <cstdlib>
#include <cstring>

// The world before seeds, kept verbatim: seed 0 must stay exactly this.
static double old_height(double x, double y) {
    struct OldHill {
        double x, y, height, width;
    };
    static constexpr OldHill kHills[] = {{-4.0, 2.5, 0.9, 1.6},
                                      {-1.0, -5.0, 1.1, 1.7},
                                      {-5.0, -5.0, 0.7, 1.3},
                                      {2.5, 7.5, 0.8, 1.4}};
    double h = 0.15 + 0.15 * std::sin(0.7 * x) * std::cos(0.5 * y); // gentle rolling
    for (const OldHill& hill : kHills) {
        const double d2 = (x - hill.x) * (x - hill.x) + (y - hill.y) * (y - hill.y);
        h += hill.height * std::exp(-d2 / (2 * hill.width * hill.width));
    }
    const double t = std::clamp(y - 2.5, 0.0, 1.0);
    const double fade = 1 - t * t * (3 - 2 * t);
    const double u = (x - kRidgeX) / 0.35;
    return h + 1.2 * fade * std::exp(-u * u);
}

static double old_world_height(double x, double y) {
    const Rock rocks[] = {{1.5, -1.5, 0.25, 0.3}, {4.5, 2.0, 0.3, 0.4}, {-2.0, 2.0, 0.2, 0.25},
                          {2.0, 6.5, 0.3, 0.35}};
    double h = old_height(x, y);
    for (const Rock& r : rocks) {
        const double d2 = ((x - r.x) * (x - r.x) + (y - r.y) * (y - r.y)) / (r.radius * r.radius);
        if (d2 < 1) {
            h = std::max(h, old_height(r.x, r.y) + r.height * std::sqrt(1 - d2));
        }
    }
    return h;
}

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::fprintf(stderr, "%s:%d: failed: %s\n", __FILE__, __LINE__, #cond);                \
            std::exit(1);                                                                          \
        }                                                                                          \
    } while (false)

/// The true height map, with loose rocks drawn in: the cells within size/2 + 5 cm of a rock
/// raised to its ground + 0.6 size.
static std::unique_ptr<Elevation> map_with(const std::vector<SampleRock>& placed) {
    auto e = std::make_unique<Elevation>();
    for (int j = 0; j < e->height; ++j) {
        for (int i = 0; i < e->width; ++i) {
            const double x = e->origin_x + (i + 0.5) * e->resolution;
            const double y = e->origin_y + (j + 0.5) * e->resolution;
            double h = world_height(x, y);
            for (const SampleRock& r : placed) {
                if (std::hypot(x - r.x, y - r.y) < r.size / 2 + 0.05) {
                    h = terrain_height(r.x, r.y) + 0.6 * r.size;
                }
            }
            e->h[j * e->width + i] = static_cast<float>(h);
        }
    }
    return e;
}

/// A lidar turn from 2 m west of `at`, 0.4 m up: the ground on a 5 cm grid within 0.42 m of
/// `at`, and on each rock in `placed` (near `at`) a flat top at 0.6 size, on a 1.5 cm grid.
static void scan_near(Points& p, const SampleRock& at, const std::vector<SampleRock>& placed) {
    std::fill(std::begin(p.px), std::end(p.px), std::nanf(""));
    p.x = at.x - 2;
    p.y = at.y;
    p.z = terrain_height(p.x, p.y) + 0.4;
    int n = 0;
    const auto add = [&](double x, double y, double z) {
        CHECK(n < kLidarPoints);
        p.px[n] = static_cast<float>(x);
        p.py[n] = static_cast<float>(y);
        p.pz[n] = static_cast<float>(z);
        ++n;
    };
    for (double dy = -0.42; dy <= 0.42; dy += 0.05) {
        for (double dx = -0.42; dx <= 0.42; dx += 0.05) {
            const double x = at.x + dx;
            const double y = at.y + dy;
            bool under = false;
            for (const SampleRock& r : placed) {
                under = under || std::hypot(x - r.x, y - r.y) < r.size / 2 + 0.01;
            }
            if (!under) {
                add(x, y, terrain_height(x, y));
            }
        }
    }
    for (const SampleRock& r : placed) {
        if (std::hypot(r.x - at.x, r.y - at.y) > 0.3) {
            continue;
        }
        for (double dy = -r.size / 2; dy <= r.size / 2; dy += 0.015) {
            for (double dx = -r.size / 2; dx <= r.size / 2; dx += 0.015) {
                if (std::hypot(dx, dy) < r.size / 2) {
                    add(r.x + dx, r.y + dy, terrain_height(r.x, r.y) + 0.6 * r.size);
                }
            }
        }
    }
}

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

    // Each planner, on that map, from one corner to the other: around the pillar, never
    // closer to it than the robot's size.
    const Terrain terrain = terrain_of(map);
    for (int id = 0; id < kPlanners; ++id) {
        const Vector2 from(2, 0);
        const Vector2 to(0, 2);
        const auto path = run_planner(static_cast<PlannerId>(id), terrain, from, to, 1);
        CHECK(path.size() >= 3); // not straight: the pillar is in the way
        CHECK(path.front().isApprox(from) && path.back().isApprox(to));
        for (std::size_t i = 1; i < path.size(); ++i) {
            for (double f = 0; f <= 1; f += 0.01) {
                const Vector2 p = path[i - 1] + (path[i] - path[i - 1]) * f;
                CHECK((p - Vector2(1, 1)).norm() > 0.35 + kRoomRobot.radius);
            }
        }
        const Path m = to_message(static_cast<PlannerId>(id), 1, 0, path, 2.0, terrain);
        CHECK(m.count >= 3 && m.count <= kMaxPath);
        CHECK(m.length > 2.9 && m.length < 4.5);
        CHECK(m.clearance > 0.0 && m.turning > 0.0);
        std::printf("%-4s %.2f m, %.2f m clear, %.1f rad\n", kPlannerNames[id],
                    static_cast<double>(m.length), static_cast<double>(m.clearance),
                    static_cast<double>(m.turning));
    }

    // Choosing: the cheapest, but no switching for a small gain.
    Path a{};
    a.count = 2;
    a.length = 3.0F;
    a.clearance = 0.5F;
    Path b = a;
    b.length = 2.9F;
    Path none{};
    const Path* const both[kPlanners] = {&a, &b, &none, nullptr};
    CHECK(choose(both, -1) == 1); // cheapest
    CHECK(choose(both, 0) == 0);  // 0.1 m cheaper is not enough to switch
    b.length = 2.0F;
    CHECK(choose(both, 0) == 1);
    b.clearance = 0.05F; // shorter but close to a wall: 1.2 m of penalty
    CHECK(cost_of(b) > cost_of(a) && choose(both, -1) == 0);
    const Path* const empty[kPlanners] = {&none, nullptr, nullptr, nullptr};
    CHECK(choose(empty, 0) == -1);

    // Following: ahead goes straight, a path to the left turns left.
    Path ahead{};
    ahead.count = 2;
    ahead.x[1] = 1.0F;
    const Twist go = follow(ahead, Odom{});
    CHECK(go.speed > 0.5 && std::abs(go.turn_rate) < 1e-9);
    Path left = ahead;
    left.x[1] = 0.0F;
    left.y[1] = 1.0F;
    CHECK(follow(left, Odom{}).turn_rate > 0);
    std::printf("planning ok\n");

    // The hills: finite everywhere, gentle at the route, a ridge too steep to cross on the
    // first leg and a way around it on the far one.
    const double half = kTerrainSize / 2;
    double top = 0;
    for (double y = -half; y <= half; y += 0.05) {
        for (double x = -half; x <= half; x += 0.05) {
            CHECK(std::isfinite(terrain_height(x, y)) && terrain_height(x, y) >= 0);
            top = std::max(top, world_height(x, y));
        }
    }
    CHECK(top < kTerrainTop);
    const double degree = std::numbers::pi / 180;
    for (const auto& p : kTerrainRoute) {
        for (double dy = -0.5; dy <= 0.5; dy += 0.1) {
            for (double dx = -0.5; dx <= 0.5; dx += 0.1) {
                CHECK(terrain_slope(p[0] + dx, p[1] + dy) < 10 * degree);
            }
        }
    }
    double steepest = 0;
    for (double x = 0; x <= 6; x += 0.05) {
        steepest = std::max(steepest, terrain_slope(x, 0));
    }
    CHECK(steepest > 30 * degree);
    for (double x = 0; x <= 6; x += 0.05) {
        CHECK(terrain_slope(x, 5) < 25 * degree);
    }
    const std::vector<float> samples = terrain_samples();
    CHECK(samples.size() == static_cast<std::size_t>(kTerrainSamples * kTerrainSamples));
    for (const int i : {0, 37, 80, 160}) {
        for (const int j : {0, 81, 160}) {
            CHECK(samples[static_cast<std::size_t>(j * kTerrainSamples + i)] ==
                  static_cast<float>(terrain_height(-half + 0.1 * i, -half + 0.1 * j)));
        }
    }
    for (const Rock& r : terrain_rocks()) {
        CHECK(world_height(r.x, r.y) > terrain_height(r.x, r.y) + 0.9 * r.height);
    }
    std::printf("terrain ok\n");

    // Worlds from a seed: seed 0 is the world above, exactly; others are drawn, drivable and
    // the same every time.
    for (double y = -half; y <= half; y += 0.25) {
        for (double x = -half; x <= half; x += 0.25) {
            CHECK(make_ground(0).height(x, y) == old_height(x, y));
            CHECK(make_ground(0).height_with_rocks(x, y) == old_world_height(x, y));
        }
    }
    bool differ = false;
    for (unsigned seed = 1; seed <= 50; ++seed) {
        const Ground ground = make_ground(seed);
        const Ground again = make_ground(seed);
        CHECK(ground.drivable());
        CHECK(ground.height(3, 0) - ground.height(1.5, 0) > 0.5); // the ridge blocks the first leg
        for (const Rock& r : ground.rocks) { // corners stay clear of the rover's margin
            for (const auto& c : kTerrainRoute) {
                CHECK(std::hypot(r.x - c[0], r.y - c[1]) - r.radius >= 0.8);
            }
        }
        for (int k = 0; k < 100; ++k) {
            const double x = -half + 0.16 * k;
            const double y = half - 0.13 * k;
            CHECK(ground.height_with_rocks(x, y) == again.height_with_rocks(x, y));
            CHECK(ground.height(x, y) >= 0 && ground.height_with_rocks(x, y) < kTerrainTop);
            if (seed == 2 && ground.height(x, y) != make_ground(1).height(x, y)) {
                differ = true;
            }
        }
    }
    CHECK(differ);
    std::printf("worlds ok\n");

    // A waypoint inside a rock's margin (seed 8 of the first generator: this rock, 0.43 m from
    // the corner at (6, 5)): the planners aim at the nearest free spot, and reaching that spot
    // counts as reaching the waypoint.
    {
        Ground rocky = make_ground(0);
        rocky.rocks = {{6.6, 5.41, 0.3, 0.31}};
        auto e = std::make_unique<Elevation>();
        for (int j = 0; j < e->height; ++j) {
            for (int i = 0; i < e->width; ++i) {
                const double x = e->origin_x + (i + 0.5) * e->resolution;
                const double y = e->origin_y + (j + 0.5) * e->resolution;
                e->h[j * e->width + i] = static_cast<float>(rocky.height_with_rocks(x, y));
            }
        }
        const auto rocky_map = std::make_unique<TerrainMap>(to_terrain(*e));
        const Terrain t = terrain_of(*rocky_map);
        const Vector2 corner(6, 5);
        CHECK(t.cell_blocked(t.col(6), t.row(5)));
        CHECK(run_planner(kAStar, t, {6, 0}, corner, 1, kHillsTuning).empty());
        const Vector2 spot = reachable_goal(t, corner);
        CHECK(!t.cell_blocked(t.col(spot.x()), t.row(spot.y())));
        CHECK((spot - corner).norm() > 0 && (spot - corner).norm() <= 1.0);
        CHECK(!run_planner(kAStar, t, {6, 0}, spot, 1, kHillsTuning).empty());
        CHECK(reachable_goal(t, Vector2(0, 0)) == Vector2(0, 0)); // a free goal stays
        Terrain walled = t;
        std::fill(walled.blocked.begin(), walled.blocked.end(), 1);
        CHECK(reachable_goal(walled, corner) == corner); // nowhere free: the goal as it was

        // A rock nearer the corner puts the spot past the route's 0.4 m: reaching it counts.
        const Odom near{0, 6.8, 5, 0, 0, 0};
        Route corners({{6, 5}, {0, 5}}, 0.4);
        CHECK(!corners.advance(near));
        CHECK(corners.advance(near, std::pair{6.8, 5.0}));
        CHECK(corners.goal().waypoint == 1);
    }
    std::printf("blocked waypoint ok\n");

    // Scenario files: key = value lines, # comments; the command line wins.
    {
        const ScenarioSpec spec = parse_scenario(
            "# the route\nseed = 7\nmap = truth   # real heights\n\n  speed=8\n",
            {"time_limit=30", "seed=9"});
        CHECK(spec.seed == 9 && spec.map == "truth" && spec.speed == 8 && spec.time_limit == 30);
        const ScenarioSpec plain = parse_scenario("", {});
        CHECK(plain.seed == 0 && plain.map == "sensors" && plain.speed == 4 &&
              plain.time_limit == 240 && plain.driver == "controller");
        CHECK(parse_scenario("driver = rl\n", {}).driver == "rl");
        CHECK(parse_scenario("driver = rl\n", {"driver=controller"}).driver == "controller");
        CHECK(driver_program("controller") == "controller --3d");
        CHECK(driver_program("rl") == "rl_driver");
        const auto rejects = [](const std::string& text, const std::string& word) {
            try {
                (void)parse_scenario(text, {});
            } catch (const std::invalid_argument& e) {
                return std::string(e.what()).find(word) != std::string::npos;
            }
            return false;
        };
        CHECK(rejects("colour = red\n", "colour"));
        CHECK(rejects("speed = fast\n", "speed"));
        CHECK(rejects("speed = 0\n", "speed"));
        CHECK(rejects("time_limit = -5\n", "time_limit"));
        CHECK(rejects("seed = -1\n", "seed"));
        CHECK(rejects("map = moon\n", "map"));
        CHECK(rejects("seed 7\n", "seed 7"));
        CHECK(rejects("driver = autopilot\n", "driver"));
        CHECK(rejects("mission =\n", "mission"));
        CHECK(parse_scenario("mission = missions/tour.mission # the tour\n", {}).mission ==
              "missions/tour.mission");
        CHECK(parse_scenario("", {}).mission.empty());
        CHECK(header_matches(kCsvHeader));
        CHECK(header_matches(std::string(kCsvHeader) + "\r")); // written on Windows
        CHECK(!header_matches("seed,map,result,time_s,distance_m"));
        CHECK(!header_matches(""));
    }

    // Run statistics: distance and climb, tilt, the planners' wins, and the end of a run.
    {
        RunStats stats;
        CHECK(!stats.result(10, 240));
        stats.pose({0, 0, 0, 0, 0, 0, 0});
        stats.pose({1, 3, 4, 1, 5 * degree, -12 * degree, 0});
        stats.pose({2, 3, 4, 0.5, 0, 3 * degree, 0});
        CHECK(std::abs(stats.distance() - 5) < 1e-9);
        CHECK(std::abs(stats.climbed() - 1) < 1e-9);
        CHECK(std::abs(stats.max_roll_deg() - 5) < 1e-9);
        CHECK(std::abs(stats.max_pitch_deg() - 12) < 1e-9);
        for (const int winner : {0, 0, 2, -1, 2, 3}) {
            Decision d;
            d.winner = winner;
            stats.decision(d);
        }
        CHECK(stats.wins(kAStar) == 2 && stats.wins(kPrm) == 0 && stats.wins(kRrt) == 2 &&
              stats.wins(kRrtStar) == 1);
        CHECK(stats.switches() == 2);
        stats.restarted();
        CHECK(!stats.result(239, 240));
        CHECK(stats.result(241, 240) == "timeout");
        stats.goal({6, 0, 1, 0});
        CHECK(!stats.result(100, 240));
        stats.goal({0, 0, 0, 1});
        CHECK(stats.result(100, 240) == "reached");
        ScenarioSpec spec;
        spec.seed = 7;
        spec.map = "truth";
        spec.driver = "rl";
        const std::string row = stats.csv_row(spec, "reached", 100);
        CHECK(row == "7,truth,reached,100.0,5.00,1.00,5.0,12.0,2,0,2,1,2,1,rl,0,0,0");
        CHECK(std::count(kCsvHeader, kCsvHeader + std::strlen(kCsvHeader), ',') == 17);
        CHECK(std::string(kCsvHeader)
                  .ends_with(",restarts,driver,steps_done,steps_skipped,skipped_no_rock"));
        RunStats tipping;
        tipping.goal({0, 0, 0, 1});
        tipping.pose({5, 1, 1, 0, 0, 31 * degree, 0});
        CHECK(tipping.result(5, 240) == "tipped"); // tipping over counts, even after the lap
    }

    // With a mission, its status ends the run, not the lap its goal says at the end.
    {
        RunStats stats;
        stats.expect_mission();
        const auto status = [](MissionState state, int step, int skipped) {
            MissionStatus m;
            m.no_rock = skipped > 0 ? 1 : 0;
            m.step = step;
            m.steps = 5;
            m.state = static_cast<int>(state);
            m.skipped = skipped;
            return m;
        };
        stats.goal({0, 0, 0, 1}); // mission's last hold has lap 1
        CHECK(!stats.result(50, 240));
        stats.mission(status(MissionState::Running, 3, 1));
        CHECK(!stats.result(50, 240));
        CHECK(stats.result(241, 240) == "timeout");
        stats.mission(status(MissionState::Done, 5, 1));
        CHECK(stats.result(60, 240) == "done");
        ScenarioSpec spec;
        CHECK(stats.csv_row(spec, "done", 60).ends_with(",controller,5,1,1"));
        RunStats failing;
        failing.expect_mission();
        failing.mission(status(MissionState::Failed, 2, 0));
        CHECK(failing.result(30, 240) == "mission_failed");
        CHECK(failing.csv_row(spec, "mission_failed", 30).ends_with(",1,0,0")); // step 1 done
    }
    std::printf("scenario ok\n");

    // The 3D lidar: rings from -15 to +15 degrees, unit rays, a miss is NaN.
    double ray[3];
    lidar_ray(0, 0, ray);
    CHECK(std::abs(std::asin(ray[2]) + 15 * degree) < 1e-9 && ray[0] > 0);
    lidar_ray(kLidarRings - 1, 90, ray);
    CHECK(std::abs(std::asin(ray[2]) - 15 * degree) < 1e-9 && ray[1] > 0);
    CHECK(std::abs(std::hypot(ray[0], ray[1], ray[2]) - 1) < 1e-12);
    const double origin[3] = {1, 2, 3};
    const double dir[3] = {0, 0, -1};
    float px = 0;
    float py = 0;
    float pz = 0;
    ray_to_point(origin, dir, -1, px, py, pz);
    CHECK(std::isnan(px) && std::isnan(py) && std::isnan(pz));
    ray_to_point(origin, dir, 2, px, py, pz);
    CHECK(px == 1.0F && py == 2.0F && pz == 1.0F);
    std::printf("lidar ok\n");

    // What can be driven, from the true heights: the ridge is blocked, the start is not.
    auto truth = std::make_unique<Elevation>();
    for (int j = 0; j < truth->height; ++j) {
        for (int i = 0; i < truth->width; ++i) {
            truth->h[j * truth->width + i] = static_cast<float>(
                world_height(-8 + 0.1 * (i + 0.5), -8 + 0.1 * (j + 0.5)));
        }
    }
    truth->h[5 * truth->width + 5] = std::numeric_limits<float>::quiet_NaN();
    const auto drivable = std::make_unique<TerrainMap>(to_terrain(*truth));
    const auto cell = [&](double x, double y) {
        const int i = static_cast<int>(std::floor((x + 8) / 0.1));
        const int j = static_cast<int>(std::floor((y + 8) / 0.1));
        return drivable->cost[j * drivable->width + i];
    };
    CHECK(cell(3.0, 0.0) == kCellBlocked);
    CHECK(cell(0.0, 0.0) < 50);
    CHECK(drivable->cost[5 * drivable->width + 5] == kUnknown);

    // Lidar points into heights: a miss (NaN) changes nothing.
    ihrs::algo::perception::ElevationMap seen = make_elevation_map();
    auto points = std::make_unique<Points>();
    for (int k = 0; k < kLidarPoints; ++k) {
        points->px[k] = points->py[k] = points->pz[k] = std::numeric_limits<float>::quiet_NaN();
    }
    points->z = 1;
    points->px[7] = 1.05F;
    points->py[7] = 1.05F;
    points->pz[7] = 0.4F;
    add_points(seen, *points);
    const auto heights = std::make_unique<Elevation>(to_elevation(seen, 0));
    int known = 0;
    for (const float h : heights->h) {
        known += std::isnan(h) ? 0 : 1;
    }
    CHECK(known == 1);
    CHECK(std::abs(heights->h[90 * heights->width + 90] - 0.4F) < 1e-6F);
    std::printf("terrain map ok\n");

    // Planning on the hills: the rover is bigger, the ridge is a wall, the start stays free.
    const Terrain hills = terrain_of(*drivable);
    CHECK(hills.body.radius == kRover.radius);
    CHECK(hills.cell_blocked(hills.col(3.0), hills.row(0.0)));
    CHECK(space_of(hills, Vector2(0, 0)).is_free(Vector2(0, 0)));
    auto wide = std::make_unique<TerrainMap>(*drivable);
    wide->width = wide->height = 170;
    const Terrain capped = terrain_of(*wide);
    CHECK(capped.width == kElevationCells && capped.height == kElevationCells);
    auto wide_heights = std::make_unique<Elevation>(*truth);
    wide_heights->width = wide_heights->height = 170;
    const auto wide_terrain = std::make_unique<TerrainMap>(to_terrain(*wide_heights));
    CHECK(wide_terrain->width == kElevationCells);

    // A* goes around the ridge's north end, where it fades out.
    const auto around = run_planner(kAStar, hills, {0, 0}, {6, 0}, 1, kHillsTuning);
    CHECK(!around.empty());
    int near_ridge = 0;
    for (const Vector2& q : around) {
        if (std::abs(q.x() - kRidgeX) < 0.3) {
            ++near_ridge;
            CHECK(q.y() > 2.0);
        }
    }
    CHECK(near_ridge > 0);
    const double around_m = ap::pathLength(around);
    std::printf("around the ridge: %.1f m\n", around_m);
    CHECK(around_m > 10 && around_m < 18);

    // Climb: the metres gained along a path, over a 0.5 m hill; unknown heights are skipped.
    auto bump = std::make_unique<Elevation>();
    for (int j = 0; j < bump->height; ++j) {
        for (int i = 0; i < bump->width; ++i) {
            const double x = -8 + 0.1 * (i + 0.5);
            const double y = -8 + 0.1 * (j + 0.5);
            bump->h[j * bump->width + i] = static_cast<float>(0.5 * std::exp(-(x * x + y * y) / 2));
        }
    }
    const auto bump_map = std::make_unique<TerrainMap>(to_terrain(*bump));
    const Terrain over = terrain_of(*bump_map);
    const std::vector<Vector2> across{{-4, 0}, {4, 0}};
    const Path climbed = to_message(kAStar, 0, 0, across, 1.0, over);
    std::printf("climb over the bump: %.2f m, steepest %.1f deg\n", climbed.climb,
                climbed.steepest * 180 / std::numbers::pi);
    CHECK(std::abs(climbed.climb - 0.5F) < 0.1F);
    CHECK(climbed.steepest > 0.2F && climbed.steepest < 0.4F);
    for (int j = 0; j < bump->height; ++j) {
        for (int i = 90; i < 95; ++i) {
            bump->h[j * bump->width + i] = std::numeric_limits<float>::quiet_NaN();
        }
    }
    const auto holes = std::make_unique<TerrainMap>(to_terrain(*bump));
    const Path gaps = to_message(kAStar, 0, 0, across, 1.0, terrain_of(*holes));
    CHECK(std::isfinite(gaps.climb) && std::isfinite(gaps.steepest) && std::isfinite(cost_of(gaps)));

    // In 2D, nothing to climb: the cost is what it was.
    Path flat{};
    flat.count = 2;
    flat.length = 2;
    flat.turning = 1;
    flat.clearance = 0.5F;
    CHECK(std::abs(cost_of(flat) - 2.15) < 1e-6);
    std::printf("planning on hills ok\n");

    // On slopes the rover slows down, and it stops before it can tip over.
    const double deg = std::numbers::pi / 180;
    CHECK(slow_down(0, 0) == 1.0);
    CHECK(slow_down(5 * deg, -8 * deg) == 1.0);
    CHECK(slow_down(0, 20 * deg) > 0.3 && slow_down(0, 20 * deg) < 1.0);
    CHECK(std::abs(slow_down(-25 * deg, 0) - 0.3) < 1e-9);
    CHECK(slow_down(31 * deg, 0) == 0.0 && slow_down(0, -30 * deg) == 0.0);

    // A rover-sized arrival distance.
    Route loose({{1, 0}, {2, 0}}, 0.4);
    CHECK(!loose.advance(Odom{0, 0.5, 0, 0, 0, 0}));
    CHECK(loose.advance(Odom{0, 0.7, 0, 0, 0, 0}) && loose.goal().waypoint == 1);

    // Without a path the 2D robot drives straight at its goal; the rover waits for a plan,
    // since straight ahead may be a ridge.
    const Goal east{6, 0, 1, 0};
    const Odom here{0, 0, 0, 0, 0, 0};
    const Pose3d level{};
    CHECK(autopilot(nullptr, east, here, nullptr).speed > 0.5);
    const Twist wait = autopilot(nullptr, east, here, &level);
    CHECK(wait.speed == 0 && wait.turn_rate == 0);
    Path line{};
    line.count = 2;
    line.x[1] = 6;
    CHECK(autopilot(&line, east, here, &level).speed > 0.5);
    Pose3d steep{};
    steep.pitch = 31 * deg;
    CHECK(autopilot(&line, east, here, &steep).speed == 0);
    // The rule both drivers hold still by: no fresh path, at the goal, or tilted 30 degrees.
    CHECK(hold_still(nullptr, east, here, level));
    CHECK(!hold_still(&line, east, here, level));
    CHECK(hold_still(&line, east, here, steep));
    CHECK(hold_still(&line, Goal{0.1, 0, 1, 0}, here, level));
    Pose3d tilted_29{};
    tilted_29.roll = 29 * deg;
    CHECK(!hold_still(&line, east, here, tilted_29));
    std::printf("slopes ok\n");

    // Detours become goals the planners see as new; at its goal the rover holds still.
    const Goal side = detour_goal(Detour{1, 2, 3, 1}, 2);
    CHECK(side.x == 1 && side.y == 2 && side.waypoint == kDetourWaypoint + 3 && side.lap == 2);
    const Goal close_by{0.1, 0, 1003, 0};
    const Twist hold = autopilot(&line, close_by, here, &level);
    CHECK(hold.speed == 0 && hold.turn_rate == 0);
    const Goal half_metre{0.5, 0, 1003, 0};
    CHECK(autopilot(&line, half_metre, here, &level).speed > 0);
    std::printf("detours ok\n");

    // The viewer's terrain picture: north up, unknown grey, blocked hatched red, higher is
    // brighter.
    auto shades = std::make_unique<TerrainMap>();
    for (int k = 0; k < kElevationCells * kElevationCells; ++k) {
        shades->h[k] = 0;
        shades->cost[k] = 0;
    }
    const auto at = [&](int i, int j) { return j * kElevationCells + i; };
    shades->cost[at(0, 0)] = kUnknown;
    shades->h[at(0, 0)] = std::numeric_limits<float>::quiet_NaN();
    shades->cost[at(1, 0)] = kCellBlocked; // on a stripe: (1 + 0) % 4 < 2
    shades->cost[at(2, 0)] = kCellBlocked; // between stripes
    shades->h[at(3, 0)] = 1.5F;
    std::vector<std::uint32_t> pixels;
    terrain_pixels(*shades, pixels);
    CHECK(pixels.size() == static_cast<std::size_t>(kElevationCells * kElevationCells));
    const auto pixel = [&](int i, int j) { // row 0 of the picture is the north edge
        return pixels[static_cast<std::size_t>((kElevationCells - 1 - j) * kElevationCells + i)];
    };
    const auto red = [](std::uint32_t c) { return static_cast<int>(c >> 16 & 0xFF); };
    const auto green = [](std::uint32_t c) { return static_cast<int>(c >> 8 & 0xFF); };
    const auto bright = [&](std::uint32_t c) { return red(c) + green(c) + static_cast<int>(c & 0xFF); };
    CHECK(pixel(0, 0) == kUnknownPixel);
    CHECK(red(pixel(1, 0)) > 2 * green(pixel(1, 0)) && red(pixel(2, 0)) > 2 * green(pixel(2, 0)));
    CHECK(bright(pixel(1, 0)) > bright(pixel(2, 0)));
    CHECK(bright(pixel(3, 0)) > bright(pixel(4, 0)));
    CHECK((pixel(4, 0) >> 24) == 0xFF);
    std::printf("terrain colours ok\n");

    // The arm: the IK and the forward kinematics agree, in the rover frame.
    const double down = std::numbers::pi / 2;
    const auto near = [](const std::array<double, 3>& tip, double x, double y, double z) {
        return std::hypot(tip[0] - x, tip[1] - y, tip[2] - z) < 1e-6;
    };
    const auto in_limits = [](const ArmCommand& c) {
        const ReachArmJoints& lo = kArmLimits.min;
        const ReachArmJoints& hi = kArmLimits.max;
        const double l[5] = {lo.waist, lo.shoulder, lo.elbow, lo.wrist_pitch, lo.wrist_roll};
        const double h[5] = {hi.waist, hi.shoulder, hi.elbow, hi.wrist_pitch, hi.wrist_roll};
        for (int k = 0; k < 5; ++k) {
            if (!(c.joint[k] >= l[k] && c.joint[k] <= h[k])) {
                return false;
            }
        }
        return c.opening >= 0 && c.opening <= kMaxOpening;
    };
    const double tips[][3] = {{0.6, 0, -0.12}, {0.7, 0.3, -0.1}, {0.5, -0.2, 0}};
    for (const auto& t : tips) {
        const auto c = arm_reach(t[0], t[1], t[2], down, 0, 0.1);
        CHECK(c.has_value() && near(arm_tip(c->joint), t[0], t[1], t[2]) && in_limits(*c));
    }
    CHECK(near(arm_tip(arm_stow().joint), 0.40, 0, 0.35) && in_limits(arm_stow()));
    CHECK(near(arm_tip(arm_over_bin().joint), -0.18, 0, 0.30) && in_limits(arm_over_bin()));
    CHECK(std::abs(arm_over_bin().joint[4]) < 1e-9); // no wrist spin on the way to the bin
    // A rock's centre on flat ground, 0.3 and 0.6 m ahead of the arm's base.
    CHECK(arm_reach(0.55, 0, -0.12, down, 0, 0.1).has_value());
    CHECK(arm_reach(0.85, 0, -0.12, down, 0, 0.1).has_value());
    CHECK(!arm_reach(1.5, 0, -0.12, down, 0, 0.1).has_value());

    // Jogging the arm from the keyboard.
    ArmJog jog;
    CHECK(!jog.press('w') && !jog.seeded); // no arm state yet: nothing to jog from
    ArmState state;
    state.joint[0] = 0.3;
    state.joint[2] = -1.0;
    state.opening = 0.05;
    jog.seed(state);
    CHECK(jog.press('w') && std::abs(jog.command.joint[0] - 0.35) < 1e-12);
    CHECK(jog.press('d') && jog.press('w') && std::abs(jog.command.joint[1] - 0.05) < 1e-12);
    CHECK(jog.press('a') && jog.press('a') && jog.selected == 4);
    CHECK(jog.press('d') && jog.selected == 0);
    for (int k = 0; k < 100; ++k) {
        jog.press(']');
    }
    CHECK(jog.command.opening == kMaxOpening);
    for (int k = 0; k < 100; ++k) {
        jog.press('[');
    }
    CHECK(jog.command.opening == 0);
    for (int k = 0; k < 200; ++k) {
        jog.press('w');
    }
    CHECK(jog.command.joint[0] == kArmLimits.max.waist);
    CHECK(!jog.press('x'));
    CHECK(jog.press('h') && near(arm_tip(jog.command.joint), 0.40, 0, 0.35));
    std::printf("arm ok\n");

    // The loose rocks lie on gentle ground, apart from the big rocks and the terrain probes.
    const auto sample_list = sample_rocks();
    CHECK(sample_list.size() == 6);
    for (const SampleRock& r : sample_list) {
        CHECK(r.size >= 0.06 && r.size <= 0.12 && r.mass >= 0.2 && r.mass <= 0.8);
        CHECK(terrain_slope(r.x, r.y) < 12 * std::numbers::pi / 180);
        for (const Rock& big : terrain_rocks()) {
            CHECK(std::hypot(big.x - r.x, big.y - r.y) >= 0.5);
        }
        const double probes[][2] = {{3, -2}, {-4, 2.5}, {6, 5}};
        for (const auto& p : probes) {
            CHECK(std::hypot(p[0] - r.x, p[1] - r.y) >= 1.0);
        }
        CHECK(world_height(r.x, r.y) == terrain_height(r.x, r.y)); // not in the true map
    }
    std::printf("sample rocks ok\n");

    // The height map leaves out what the rover carries: points close to the lidar.
    {
        auto own = make_elevation_map();
        auto scan = std::make_unique<Points>();
        scan->x = 0;
        scan->y = 0;
        scan->z = 0.4;
        std::fill(std::begin(scan->px), std::end(scan->px), std::nanf(""));
        scan->px[0] = 0.5f; // a rock in the gripper
        scan->py[0] = 0;
        scan->pz[0] = 0.3f;
        scan->px[1] = 2.0f; // the ground
        scan->py[1] = 0;
        scan->pz[1] = 0.0f;
        add_points(own, *scan);
        int i = 0;
        int j = 0;
        CHECK(own.cellOf(0.5, 0.0, i, j) && !own.isKnown(i, j));
        CHECK(own.cellOf(2.0, 0.0, i, j) && own.isKnown(i, j) && std::abs(own.height(i, j)) < 1e-6);
        std::printf("own load ok\n");
    }

    // Rocks from the truth_list: those in the bin are collected, not to be found.
    {
        Rocks truth_list;
        truth_list.time = 3;
        truth_list.count = 3;
        truth_list.rock[0] = {0, 0, 1, 1, 0, 0.1f};
        truth_list.rock[1] = {1, 1, 2, 2, 0, 0.1f};
        truth_list.rock[2] = {2, 0, 3, 3, 0, 0.1f};
        const Rocks r = rocks_from_truth(truth_list);
        CHECK(r.count == 2 && r.rock[0].id == 0 && r.rock[1].id == 2 && r.time == 3);
    }

    // Rocks from the lidar. The real hills, ridge and boulders hold no candidates.
    {
        RockTracker none_found;
        none_found.on_elevation(*map_with({}));
        auto bare = std::make_unique<Points>();
        scan_near(*bare, sample_rocks()[0], {});
        none_found.on_points(*bare);
        CHECK(none_found.rocks(0).count == 0);
    }
    {
        const auto six = sample_rocks();
        // The id of the rock within 3 cm of (x, y), or -1.
        const auto id_near = [](const Rocks& r, double x, double y) {
            for (int k = 0; k < r.count; ++k) {
                if (std::hypot(r.rock[k].x - x, r.rock[k].y - y) < 0.03) {
                    return r.rock[k].id;
                }
            }
            return -1;
        };
        RockTracker tracker;
        auto scan = std::make_unique<Points>();
        const auto look_at_all = [&](const std::vector<SampleRock>& placed) {
            tracker.on_elevation(*map_with(placed));
            for (const SampleRock& r : placed) {
                scan_near(*scan, r, placed);
                tracker.on_points(*scan);
            }
        };
        tracker.on_elevation(*map_with(six));
        CHECK(tracker.rocks(0).count == 0); // bumps are candidates, not rocks yet
        look_at_all(six);
        Rocks r = tracker.rocks(1);
        CHECK(r.count == 6);
        int ids[6];
        for (int k = 0; k < 6; ++k) {
            const SampleRock& want = six[static_cast<std::size_t>(k)];
            ids[k] = id_near(r, want.x, want.y);
            CHECK(ids[k] >= 0);
            for (int other = 0; other < k; ++other) {
                CHECK(ids[other] != ids[k]);
            }
        }
        look_at_all(six); // seen again: the same rocks
        r = tracker.rocks(2);
        CHECK(r.count == 6 && id_near(r, six[4].x, six[4].y) == ids[4]);

        auto moved = six;
        moved[0].x += 0.1; // nudged: the same rock
        look_at_all(moved);
        r = tracker.rocks(3);
        CHECK(r.count == 6 && id_near(r, moved[0].x, moved[0].y) == ids[0]);

        // Rock 2 taken: 2 turns of ground where it was keep it, the third forgets it.
        auto taken = moved;
        taken.erase(taken.begin() + 2);
        scan_near(*scan, six[2], taken);
        tracker.on_points(*scan);
        tracker.on_points(*scan);
        CHECK(tracker.rocks(4).count == 6);
        tracker.on_points(*scan);
        r = tracker.rocks(5);
        CHECK(r.count == 5 && id_near(r, six[2].x, six[2].y) < 0);
        tracker.on_elevation(*map_with(moved)); // its mark stays in the map: still gone
        scan_near(*scan, six[2], taken);
        tracker.on_points(*scan);
        CHECK(tracker.rocks(6).count == 5);

        // Rock 3: two turns without it, then it again: kept.
        auto hidden = taken;
        hidden.erase(hidden.begin() + 2); // six[3]
        scan_near(*scan, six[3], hidden);
        tracker.on_points(*scan);
        tracker.on_points(*scan);
        scan_near(*scan, six[3], taken);
        tracker.on_points(*scan);
        scan_near(*scan, six[3], hidden);
        tracker.on_points(*scan);
        r = tracker.rocks(7);
        CHECK(r.count == 5 && id_near(r, six[3].x, six[3].y) == ids[3]);

        // Rock 1 moved 0.5 m: a new rock, the next id.
        moved = taken;
        moved[1].x += 0.5;
        tracker.on_elevation(*map_with(moved));
        scan_near(*scan, moved[1], moved);
        tracker.on_points(*scan);
        CHECK(id_near(tracker.rocks(8), moved[1].x, moved[1].y) == 6);

        // Rock 4 collected: forgotten at once (the lidar ignores the first metre, so its place
        // cannot be seen bare from beside it), and not found again there.
        const int before = tracker.rocks(9).count;
        tracker.forget(99); // no such rock
        CHECK(tracker.rocks(9).count == before);
        tracker.forget(ids[4]);
        r = tracker.rocks(9);
        CHECK(r.count == before - 1 && id_near(r, six[4].x, six[4].y) < 0);
        scan_near(*scan, six[4], moved); // its points again, or its mark in the map
        tracker.on_points(*scan);
        tracker.on_points(*scan);
        tracker.on_points(*scan);
        CHECK(id_near(tracker.rocks(10), six[4].x, six[4].y) < 0);
    }
    {
        // When the collector's count rises (as it goes idle, target -1), the rock it was
        // after is collected.
        CollectedWatch watch;
        const auto report = [](int target, int collected) {
            CollectorState c{};
            c.target = target;
            c.collected = collected;
            return c;
        };
        CHECK(!watch.update(report(2, 3)));  // the first message: only noted
        CHECK(!watch.update(report(2, 3)));  // busy, no change
        CHECK(watch.update(report(-1, 4)) == 2);
        CHECK(!watch.update(report(-1, 4))); // idle, no change
        CHECK(!watch.update(report(-1, 0))); // a collector restarted
        CHECK(!watch.update(report(-1, 1))); // a rise with no target seen since: nothing known
        CHECK(!watch.update(report(5, 1)));
        CHECK(watch.update(report(-1, 2)) == 5);
    }
    {
        // More rocks than a message holds: the first kMaxRocks by id.
        std::vector<SampleRock> many;
        for (int k = 0; k < 20; ++k) {
            many.push_back({-6.0 + 0.6 * (k % 10), k < 10 ? -6.0 : -5.0, 0.08, 0.3, 1});
        }
        RockTracker tracker;
        tracker.on_elevation(*map_with(many));
        auto scan = std::make_unique<Points>();
        for (const SampleRock& r : many) {
            scan_near(*scan, r, many);
            tracker.on_points(*scan);
        }
        const Rocks r = tracker.rocks(0);
        CHECK(r.count == kMaxRocks && r.rock[kMaxRocks - 1].id == kMaxRocks - 1);
    }
    std::printf("rock tracking ok\n");

    // The collector, step by step. The rover sits at the origin facing +x, level, on ground at
    // z 0 (its body 0.2 m up); rocks lie on that ground.
    {
        constexpr double kBody = 0.2;
        const auto rocks_at = [](std::vector<std::array<double, 3>> list) { // id, x, y
            Rocks r;
            for (const auto& [id, x, y] : list) {
                r.rock[r.count++] = {static_cast<std::int32_t>(id), 0, static_cast<float>(x),
                                     static_cast<float>(y), 0.04f, 0.08f};
            }
            return r;
        };
        CollectorInput in{};
        in.pose.z = kBody;
        in.rocks = rocks_at({{4, 3, 0}, {5, 2, 0}});
        const auto when = [&](double time) -> CollectorInput& {
            in.time = time;
            in.odom.time = time;
            in.request.reset();
            return in;
        };

        // Rover frame: yaw a quarter turn left, a point 1 m north is 1 m ahead.
        Pose3d turned{};
        turned.yaw = std::numbers::pi / 2;
        const auto local = to_rover_frame(turned, 0, 1, 0);
        CHECK(std::abs(local[0] - 1) < 1e-9 && std::abs(local[1]) < 1e-9);

        // Unknown rock, or none: nothing starts, and it says why.
        Collector c;
        when(0).request = 7;
        CollectorOutput out = c.step(in);
        CHECK(c.state(0).state == static_cast<int>(Step::Idle));
        CHECK(out.say.find("no rock 7") != std::string::npos);
        Rocks none_known;
        std::swap(in.rocks, none_known);
        when(0.02).request = -1;
        out = c.step(in);
        CHECK(c.state(0).state == static_cast<int>(Step::Idle) && !out.say.empty());
        std::swap(in.rocks, none_known);

        // The nearest: rock 5 at 2 m. A detour 0.5 m short of it.
        when(1).request = -1;
        out = c.step(in);
        CollectorState st = c.state(1);
        CHECK(st.state == static_cast<int>(Step::Approach) && st.target == 5 && st.tries == 1);
        CHECK(out.detour && out.detour->active == 1);
        CHECK(std::abs(out.detour->x - 1.5) < 1e-6 && std::abs(out.detour->y) < 1e-6);
        CHECK(out.say.find("rock 5") != std::string::npos);
        when(1.1).request = 4; // busy: ignored
        c.step(in);
        CHECK(c.state(1.1).target == 5);

        // There, but still rolling: it waits for the rover to stop.
        in.odom.x = 1.45;
        in.pose.x = 1.45;
        in.odom.speed = 0.1;
        c.step(when(4.9));
        CHECK(c.state(4.9).state == static_cast<int>(Step::Approach));
        in.odom.speed = 0;

        // Stopped: reach above it (aiming kAimBeyond past its place), open.
        out = c.step(when(5));
        CHECK(c.state(5).state == static_cast<int>(Step::Above) && out.arm);
        const auto above = arm_reach(0.55 + Collector::kAimBeyond, 0, 0.04 - kBody + 0.10,
                                     std::numbers::pi / 2, 0, kMaxOpening);
        for (int k = 0; k < 5; ++k) {
            CHECK(std::abs(out.arm->joint[k] - above->joint[k]) < 1e-6);
        }
        CHECK(out.arm->opening == kMaxOpening);
        in.rocks = rocks_at({{4, 3, 0}}); // rock 5 leaves /rocks: the pickup goes on
        c.step(when(7.9));
        CHECK(c.state(7.9).state == static_cast<int>(Step::Above));
        c.step(when(8.0));
        CHECK(c.state(8).state == static_cast<int>(Step::Down));
        out = c.step(when(10.0));
        CHECK(c.state(10).state == static_cast<int>(Step::Squeeze) && out.arm->opening == 0);
        in.arm.pad[0] = 6; // gripped: lift at once
        in.arm.pad[1] = 6;
        c.step(when(10.5));
        CHECK(c.state(10.5).state == static_cast<int>(Step::Lift));
        in.arm.opening = 0.05;
        in.arm.pad[0] = 4;
        in.arm.pad[1] = 4;
        c.step(when(13.5));
        CHECK(c.state(13.5).state == static_cast<int>(Step::Deck));
        c.step(when(16.5));
        CHECK(c.state(16.5).state == static_cast<int>(Step::OverBin));
        out = c.step(when(22.5));
        CHECK(c.state(22.5).state == static_cast<int>(Step::Release));
        CHECK(out.arm->opening == kMaxOpening);
        c.step(when(25.5));
        CHECK(c.state(25.5).state == static_cast<int>(Step::Stow));
        out = c.step(when(28.5));
        st = c.state(28.5);
        CHECK(st.state == static_cast<int>(Step::Idle) && st.collected == 1 && st.failed == 0);
        CHECK(out.detour && out.detour->active == 0);
        CHECK(out.say.find("in the bin") != std::string::npos);

        // /collect -1 right after: not rock 5 again, though /rocks may still list it.
        {
            Collector after = c;
            in.rocks = rocks_at({{5, in.odom.x + 0.5, in.odom.y}, {4, 3, 0}});
            when(29).request = -1;
            after.step(in);
            CHECK(after.state(29).target == 4);
            in.request.reset();
        }

        // Squeezing nothing: a retry from a new approach; after 3 tries it gives up.
        in.rocks = rocks_at({{4, 3, 0}});
        in.arm = ArmState{};
        double t = 30;
        when(t).request = 4;
        c.step(in);
        for (int attempt = 1; attempt <= 3; ++attempt) {
            CHECK(c.state(t).state == static_cast<int>(Step::Approach));
            CHECK(c.state(t).tries == attempt);
            if (attempt > 1) { // a retry starts by backing off to 1.1 m, to come in straight
                in.odom.x = 1.9;
                in.pose.x = 1.9;
                out = c.step(when(t += 0.1));
                CHECK(c.state(t).state == static_cast<int>(Step::Approach));
                CHECK(out.detour && std::abs(out.detour->x - 2.5) < 1e-6);
            }
            in.odom.x = 2.5; // 0.5 m short of rock 4
            in.pose.x = 2.5;
            c.step(when(t += 0.1)); // Above
            c.step(when(t += 3));   // Down
            c.step(when(t += 2));   // Squeeze
            c.step(when(t += 2));   // nothing pressed: Lift after 2 s
            CHECK(c.state(t).state == static_cast<int>(Step::Lift));
            c.step(when(t += 3)); // opening 0: not held
        }
        st = c.state(t);
        CHECK(st.state == static_cast<int>(Step::Idle) && st.failed == 1 && st.collected == 1);

        // Tilted on arrival: it waits, and after 10 s the try fails.
        Collector tilted;
        in.odom.x = 0;
        in.pose.x = 0;
        when(100).request = 4;
        tilted.step(in);
        in.odom.x = 2.5;
        in.pose.x = 2.5;
        in.pose.pitch = 20 * deg;
        tilted.step(when(101));
        CHECK(tilted.state(101).state == static_cast<int>(Step::Approach));
        tilted.step(when(111.5));
        CHECK(tilted.state(111.5).tries == 2);
        in.pose.pitch = 0;

        // Out of reach on arrival (1.5 m up, on top of something): the try fails.
        Collector far;
        in.odom.x = 0;
        in.pose.x = 0;
        in.rocks = rocks_at({{4, 1.5, 0}});
        in.rocks.rock[0].z = 1.5f;
        when(200).request = 4;
        far.step(in);
        in.odom.x = 1.0;
        in.pose.x = 1.0;
        out = far.step(when(201));
        CHECK(far.state(201).tries == 2);
        CHECK(out.say.find("out of the arm's reach") != std::string::npos);
        CHECK(out.say.find("0.50 m away, 0 degrees off") != std::string::npos);

        // Asked when already beside the rock: it backs off to 1.1 m first, then comes in.
        Collector beside;
        in.rocks = rocks_at({{4, 1.0, 0.3}});
        in.odom.x = 0.9;
        in.pose.x = 0.9;
        when(210).request = 4;
        out = beside.step(in);
        const double away = std::hypot(out.detour->x - 1.0, out.detour->y - 0.3);
        CHECK(std::abs(away - 1.1) < 1e-6);
        in.odom.x = out.detour->x;
        in.odom.y = out.detour->y;
        out = beside.step(when(215));
        CHECK(out.detour && std::abs(std::hypot(out.detour->x - 1.0, out.detour->y - 0.3) - 0.5) <
                                1e-6);
        CHECK(beside.state(215).state == static_cast<int>(Step::Approach));
        in.odom.y = 0;

        // Blocked ground on the rover's side (a ridge west of x 2.6): it stands on the free side.
        Collector detoured;
        in.rocks = rocks_at({{4, 3, 0}});
        in.odom.x = 0;
        in.pose.x = 0;
        in.blocked = [](double x, double) { return x < 2.6; };
        when(220).request = 4;
        out = detoured.step(in);
        CHECK(detoured.state(220).state == static_cast<int>(Step::Approach));
        CHECK(out.detour && out.detour->x >= 2.6);
        CHECK(std::abs(std::hypot(out.detour->x - 3, out.detour->y) - 0.5) < 1e-6);
        // Near the map's edge: it stands 1.2 m inside it, even when that is the far side.
        Collector edge;
        in.blocked = nullptr;
        in.area = std::array<double, 4>{-8, -8, 8, 8};
        in.rocks = rocks_at({{4, 7.0, 1.5}});
        in.odom.x = 9; // off the map, east of it
        in.odom.y = 1.5;
        when(225).request = 4;
        out = edge.step(in);
        CHECK(out.detour && out.detour->x <= 6.8 + 1e-9);
        CHECK(std::abs(std::hypot(out.detour->x - 7.0, out.detour->y - 1.5) - 0.5) < 1e-6);
        in.area.reset();
        in.rocks = rocks_at({{4, 3, 0}});
        in.odom.x = 0;
        in.odom.y = 0;

        // No free place beside it: refused, and --auto leaves it alone.
        Collector boxed;
        in.blocked = [](double, double) { return true; };
        when(230).request = 4;
        out = boxed.step(in);
        CHECK(boxed.state(230).state == static_cast<int>(Step::Idle));
        CHECK(boxed.state(230).failed == 1);
        CHECK(out.say.find("no free place") != std::string::npos);
        in.automatic = true;
        in.route_goal = Goal{6, 0, 1, 0};
        boxed.step(when(231));
        CHECK(boxed.state(231).state == static_cast<int>(Step::Idle));
        in.automatic = false;
        in.blocked = nullptr;

        // Passing within the arm's reach of it, though not at the detour: it holds there.
        Collector passing;
        in.rocks = rocks_at({{4, 3, 0}});
        in.odom.x = 0;
        when(235).request = 4;
        passing.step(in);
        in.odom.x = 2.45;
        in.odom.y = 0.2;
        in.odom.speed = 0.3;
        out = passing.step(when(236));
        CHECK(out.detour && std::abs(out.detour->x - 2.45) < 1e-6 &&
              std::abs(out.detour->y - 0.2) < 1e-6);
        CHECK(passing.state(236).state == static_cast<int>(Step::Approach));
        in.odom.speed = 0;
        in.odom.y = 0;

                // Stopped facing it but at the arm's far edge: it moves closer first.
        Collector edgeways;
        in.rocks = rocks_at({{4, 3, 0}});
        in.odom.x = 0;
        when(237).request = 4;
        edgeways.step(in);
        in.odom.x = 2.37; // 0.13 m short of the detour, 0.63 m from the rock
        in.pose.x = 2.37;
        out = edgeways.step(when(238));
        CHECK(edgeways.state(238).state == static_cast<int>(Step::Approach));
        CHECK(out.detour && std::abs(out.detour->x - 2.57) < 1e-6);
        CHECK(out.say.find("moving closer to rock 4") != std::string::npos);
        in.odom.x = 2.45;
        in.pose.x = 2.45;
        edgeways.step(when(239)); // in reach: holds there
        edgeways.step(when(239.1));
        CHECK(edgeways.state(239.1).state == static_cast<int>(Step::Above));

        // Stopped facing it but too close for the arm to reach down: it backs off and comes in
        // again, not reaching from there.
        Collector close;
        in.rocks = rocks_at({{4, 3, 0}});
        in.odom.x = 0;
        when(241).request = 4;
        close.step(in);
        in.odom.x = 2.62; // 0.12 m past the detour, 0.38 m from the rock
        in.pose.x = 2.62;
        out = close.step(when(242));
        CHECK(close.state(242).state == static_cast<int>(Step::Approach));
        CHECK(out.detour && std::abs(out.detour->x - 1.9) < 1e-6);
        CHECK(out.say.find("backing off from rock 4") != std::string::npos);
        in.odom.x = 1.9; // backed off: in to the stand-off, then it reaches
        in.pose.x = 1.9;
        out = close.step(when(250));
        CHECK(out.detour && std::abs(out.detour->x - 2.5) < 1e-6);
        in.odom.x = 2.5;
        in.pose.x = 2.5;
        close.step(when(258));
        close.step(when(258.1));
        CHECK(close.state(258.1).state == static_cast<int>(Step::Above));

        // Stopped with the rock behind: it backs off to the lead-in and comes in facing it
        // (a short turn towards it moved the rover 5 cm: the controller holds within 0.15 m).
        Collector backwards;
        in.rocks = rocks_at({{4, 3, 0}});
        in.odom.x = 0;
        when(240).request = 4;
        out = backwards.step(in);
        const Detour stand = *out.detour;
        CHECK(std::abs(stand.x - 2.5) < 1e-6);
        const auto face_away = [&](double x) {
            in.odom.x = x;
            in.pose.x = x;
            in.odom.theta = std::numbers::pi;
            in.pose.yaw = std::numbers::pi;
        };
        face_away(2.5);
        out = backwards.step(when(250));
        CHECK(backwards.state(250).state == static_cast<int>(Step::Approach));
        CHECK(out.detour && std::abs(out.detour->x - 1.9) < 1e-6);
        CHECK(out.say.find("backing off from rock 4") != std::string::npos);
        face_away(1.9); // at the lead-in: in to the stand-off
        out = backwards.step(when(253));
        CHECK(out.detour && std::abs(out.detour->x - 2.5) < 1e-6);
        in.odom.x = 2.5; // came in facing it: it reaches
        in.pose.x = 2.5;
        in.odom.theta = 0;
        in.pose.yaw = 0;
        backwards.step(when(256));
        backwards.step(when(256.1));
        CHECK(backwards.state(256.1).state == static_cast<int>(Step::Above));

        // Still facing away after 3 back-offs: the try fails.
        Collector stubborn;
        in.odom.x = 0;
        in.pose.x = 0;
        when(260).request = 4;
        stubborn.step(in);
        std::string said;
        for (int k = 0; k < 4; ++k) {
            face_away(2.5);
            said += stubborn.step(when(261 + 2 * k)).say;
            face_away(1.9);
            said += stubborn.step(when(262 + 2 * k)).say;
        }
        CHECK(said.find("could not line up with it") != std::string::npos);
        in.odom.theta = 0;
        in.pose.yaw = 0;
        in.odom.y = 0;
        in.pose.y = 0;

        // --auto: the nearest rock within 2 m of the leg, not yet collected.
        Collector auto_c;
        in.odom.x = 0;
        in.pose.x = 0;
        in.route_goal = Goal{6, 0, 1, 0};
        in.automatic = true;
        in.rocks = rocks_at({{1, 3, 3}, {2, 4, 1}});
        auto_c.step(when(300));
        CHECK(auto_c.state(300).target == 2);
        in.rocks = rocks_at({{1, 3, 3}});
        Collector auto_none;
        auto_none.step(when(301));
        CHECK(auto_none.state(301).state == static_cast<int>(Step::Idle));
        in.automatic = false;
        std::printf("collector ok\n");
    }

    // Carrying a rock to a spot (/carry). The rover sits at the origin facing +x, level, its
    // body 0.2 m above ground at z 0; rock 5 lies 0.55 m ahead, in the arm's reach.
    {
        constexpr double kBody = 0.2;
        const auto rocks_at = [](std::vector<std::array<double, 3>> list) { // id, x, y
            Rocks r;
            for (const auto& [id, x, y] : list) {
                r.rock[r.count++] = {static_cast<std::int32_t>(id), 0, static_cast<float>(x),
                                     static_cast<float>(y), 0.04f, 0.08f};
            }
            return r;
        };
        const auto fresh = [&] {
            CollectorInput in{};
            in.pose.z = kBody;
            in.rocks = rocks_at({{5, 0.55, 0}});
            return in;
        };
        const auto tick = [](CollectorInput& in, double time) -> CollectorInput& {
            in.time = time;
            in.odom.time = time;
            in.request.reset();
            in.carry.reset();
            return in;
        };
        const auto is = [](const Collector& c, Step want) {
            return c.state(0).state == static_cast<int>(want);
        };
        // From a /carry at t 0 to the end of OverBin (t 17.1), with the rock held.
        const auto pick_up = [&](Collector& c, CollectorInput& in, double x, double y) {
            tick(in, 0).carry = CarryRequest{-1, x, y};
            c.step(in);
            CHECK(is(c, Step::Above));
            c.step(tick(in, 3));
            CHECK(is(c, Step::Down));
            c.step(tick(in, 5));
            in.arm.pad[0] = 6;
            in.arm.pad[1] = 6;
            c.step(tick(in, 5.1));
            CHECK(is(c, Step::Lift));
            in.arm.opening = 0.05;
            in.arm.pad[0] = 4;
            in.arm.pad[1] = 4;
            c.step(tick(in, 8.1));
            CHECK(is(c, Step::Deck));
            c.step(tick(in, 11.1));
            CHECK(is(c, Step::OverBin));
            return c.step(tick(in, 17.1));
        };

        // carry_sets_down: the spot is in reach; no drive, the rock goes down where it lay
        // (its centre 0.04 m up, the fingers closed 0.01 m under it) plus 0.02 m.
        Collector c;
        CollectorInput in = fresh();
        CollectorOutput out = pick_up(c, in, 0.5, 0.25);
        CHECK(is(c, Step::Carry));
        CHECK(out.say.find("carrying rock 5 to (0.50, 0.25)") != std::string::npos);
        c.step(tick(in, 17.2));
        CHECK(is(c, Step::Lower));
        out = c.step(tick(in, 20.2)); // over the deck first, then down
        CHECK(out.arm);
        const auto low = arm_tip(out.arm->joint);
        CHECK(std::abs(low[0] - 0.5) < 1e-3 && std::abs(low[1] - 0.25) < 1e-3);
        CHECK(std::abs(low[2] - (0.04 - kBody - Collector::kBelow + Collector::kPlaceAbove)) <
              1e-3);
        CHECK(out.arm->opening == 0);
        out = c.step(tick(in, 23.2));
        CHECK(is(c, Step::Open) && out.arm->opening == kMaxOpening);
        c.step(tick(in, 26.2));
        CHECK(is(c, Step::Stow));
        out = c.step(tick(in, 29.2));
        CollectorState st = c.state(29.2);
        CHECK(st.state == static_cast<int>(Step::Idle) && st.placed == 1 && st.collected == 0);
        CHECK(out.say.find("rock 5 set down") != std::string::npos);
        CHECK(out.detour && out.detour->active == 0);

        // collect_after_carry: /collect -1 skips the rock just set down, and drops the next
        // in the bin as before.
        in.rocks = rocks_at({{5, 0.5, 0.25}, {6, 0.58, 0}});
        in.arm = ArmState{};
        tick(in, 30).request = -1;
        c.step(in);
        CHECK(c.state(30).target == 6 && is(c, Step::Above));
        c.step(tick(in, 33));
        c.step(tick(in, 35));
        in.arm.pad[0] = 6;
        in.arm.pad[1] = 6;
        c.step(tick(in, 35.1));
        in.arm.opening = 0.05;
        in.arm.pad[0] = 4;
        in.arm.pad[1] = 4;
        c.step(tick(in, 38.1));
        c.step(tick(in, 41.1));
        c.step(tick(in, 47.1));
        CHECK(is(c, Step::Release));

        // carry_drives: a spot 3 m ahead; the rover stops 0.5 m short of it, the rock held
        // over the bin all the way.
        Collector far;
        in = fresh();
        out = pick_up(far, in, 3, 0);
        CHECK(is(far, Step::Carry));
        CHECK(out.detour && out.detour->active == 1);
        CHECK(std::abs(out.detour->x - 2.5) < 1e-6 && std::abs(out.detour->y) < 1e-6);
        in.odom.speed = 0.3;
        in.odom.x = in.pose.x = 1.2;
        out = far.step(tick(in, 20));
        CHECK(is(far, Step::Carry) && out.arm);
        ArmCommand held = arm_over_bin();
        held.opening = 0;
        for (int k = 0; k < 5; ++k) {
            CHECK(std::abs(out.arm->joint[k] - held.joint[k]) < 1e-6);
        }
        CHECK(out.arm->opening == 0);
        in.odom.speed = 0;
        in.odom.x = in.pose.x = 2.48;
        far.step(tick(in, 30));
        CHECK(is(far, Step::Lower));

        // carry_far: 60 s plus 10 s per metre to get to the spot (15 m: 210 s), not the
        // pickup's 60 s.
        Collector distant;
        in = fresh();
        in.odom.x = in.pose.x = 0;
        pick_up(distant, in, 15, 0);
        in.odom.speed = 0.3;
        in.odom.x = in.pose.x = 5;
        distant.step(tick(in, 17.1 + 100));
        CHECK(is(distant, Step::Carry));
        out = distant.step(tick(in, 17.1 + 211));
        CHECK(is(distant, Step::Idle) && out.say.find("could not get there") != std::string::npos);

        // carry_slip: the grip lost on the way for 0.5 s: given up, not tried again.
        Collector slip;
        in = fresh();
        pick_up(slip, in, 3, 0);
        in.arm.pad[0] = in.arm.pad[1] = 0;
        slip.step(tick(in, 18));
        CHECK(is(slip, Step::Carry));
        out = slip.step(tick(in, 18.6));
        st = slip.state(18.6);
        CHECK(st.state == static_cast<int>(Step::Idle) && st.failed == 1 && st.placed == 0);
        CHECK(out.say.find("dropped rock 5 on the way") != std::string::npos);

        // carry_refused: a spot on the planners' map's blocked cells, one near the map's
        // edge, and a /carry while busy.
        Collector refuse;
        in = fresh();
        in.blocked = [](double x, double y) { return std::hypot(x - 3, y) < 0.3; };
        tick(in, 0).carry = CarryRequest{-1, 3, 0};
        out = refuse.step(in);
        CHECK(is(refuse, Step::Idle));
        CHECK(out.say.find("no free place to set it down at (3.00, 0.00)") != std::string::npos);
        in.blocked = nullptr;
        in.area = std::array<double, 4>{-5, -5, 3.5, 3.5};
        tick(in, 1).carry = CarryRequest{-1, 3, 0};
        out = refuse.step(in);
        CHECK(is(refuse, Step::Idle) && out.say.find("no free place") != std::string::npos);
        tick(in, 2).request = -1;
        refuse.step(in);
        tick(in, 2.1).carry = CarryRequest{-1, 0, 0};
        out = refuse.step(in);
        CHECK(out.say.find("busy with rock 5, /carry ignored") != std::string::npos);
        CHECK(refuse.state(2.1).target == 5);
        std::printf("carry ok\n");
    }

    // The collector's line in viewer3d's panel.
    {
        CHECK(collector_line(std::nullopt) == "NO /COLLECTOR");
        CollectorState idle{};
        idle.collected = 2;
        CHECK(collector_line(idle) == "COLLECTOR: IDLE  IN BIN 2  GAVE UP 0  PLACED 0");
        const CollectorState busy{3.0, static_cast<int>(Step::Lift), 4, 2, 1, 1, 3};
        CHECK(collector_line(busy) ==
              "COLLECTOR: LIFT ROCK 4  TRY 2  IN BIN 1  GAVE UP 1  PLACED 3");
        CollectorState odd{};
        odd.state = 99; // not a step
        CHECK(collector_line(odd).find("COLLECTOR: ?") == 0);
        std::printf("collector line ok\n");
    }

    // The learned driver's observation: the table in
    // docs/superpowers/plans/2026-12-26-rl-driver.md.
    {
        auto e = std::make_unique<Elevation>();
        std::fill(std::begin(e->h), std::end(e->h), 0.5F);
        const auto grid_cell = [&](int i, int j) -> float& { return e->h[j * e->width + i]; };
        Path along_x{};
        along_x.count = 5;
        for (int k = 0; k < 5; ++k) {
            along_x.x[k] = 0.05F + 0.5F * static_cast<float>(k);
            along_x.y[k] = 0.05F;
        }
        const Pose3d pose{0, 0.05, 0.05, 0.3, 0.02, -0.01, 0};
        Imu3d imu{};
        imu.gyro[0] = 0.1;
        imu.gyro[1] = -0.2;
        imu.gyro[2] = 0.3;
        Odom start{0, 0.05, 0.05, 0, 0.4, -0.1};
        const auto no_nan = [](const std::array<float, kRlObservation>& o) {
            return std::none_of(o.begin(), o.end(), [](float v) { return std::isnan(v); });
        };
        const auto heights_zero = [](const std::array<float, kRlObservation>& o, int except) {
            for (int k = 11; k < kRlObservation; ++k) {
                if (k != except && o[static_cast<std::size_t>(k)] != 0) {
                    return false;
                }
            }
            return true;
        };

        auto o = rl_observation(pose, imu, start, along_x, grid_of(*e));
        CHECK(no_nan(o) && heights_zero(o, -1));
        CHECK(std::abs(o[0] - 1.0F) < 1e-5F); // the first point 0.8 m away or more, as follow
        CHECK(std::abs(o[1]) < 1e-6F && std::abs(o[2] - 1.0F) < 1e-6F);
        CHECK(std::abs(o[3] - 2.0F) < 1e-5F);
        CHECK(o[4] == 0.02F && o[5] == -0.01F);
        CHECK(o[6] == 0.1F && o[7] == -0.2F && o[8] == 0.3F && o[9] == 0.4F && o[10] == -0.1F);

        // 1.0 m ahead, 0.5 m left: row 5, column 2.
        grid_cell(90, 85) = 0.8F;
        o = rl_observation(pose, imu, start, along_x, grid_of(*e));
        CHECK(std::abs(o[11 + 9 * 5 + 2] - 0.3F) < 1e-6F && heights_zero(o, 11 + 9 * 5 + 2));
        // Facing +y, the same spot of the rover's frame is start (-0.45, 1.05).
        grid_cell(90, 85) = 0.5F;
        grid_cell(75, 90) = 0.8F;
        Odom turned = start;
        turned.theta = std::numbers::pi / 2;
        o = rl_observation(pose, imu, turned, along_x, grid_of(*e));
        CHECK(std::abs(o[11 + 9 * 5 + 2] - 0.3F) < 1e-6F && heights_zero(o, 11 + 9 * 5 + 2));
        CHECK(o[1] < -0.99F); // the path is now on the right
        grid_cell(75, 90) = 0.5F;

        // Unknown cells and cells off the map count as 0; so does all of it if the rover's own
        // cell is unknown. Heights are clipped to 1 m.
        grid_cell(90, 85) = std::numeric_limits<float>::quiet_NaN();
        o = rl_observation(pose, imu, start, along_x, grid_of(*e));
        CHECK(no_nan(o) && heights_zero(o, -1));
        grid_cell(90, 80) = 3.0F; // 1.0 m along_x ahead: row 5, column 4, 2.5 m higher
        o = rl_observation(pose, imu, start, along_x, grid_of(*e));
        CHECK(std::abs(o[11 + 9 * 5 + 4] - 1.0F) < 1e-6F && heights_zero(o, 11 + 9 * 5 + 4));
        grid_cell(80, 80) = std::numeric_limits<float>::quiet_NaN();
        o = rl_observation(pose, imu, start, along_x, grid_of(*e));
        CHECK(no_nan(o) && heights_zero(o, -1));
        std::fill(std::begin(e->h), std::end(e->h), 0.5F);
        Odom edge = start;
        edge.x = 7.95;
        o = rl_observation(pose, imu, edge, along_x, grid_of(*e));
        CHECK(no_nan(o) && heights_zero(o, -1) && o[3] == 3.0F); // and 7.9 m from the end

        // One point, past the end, no path.
        Path one{};
        one.count = 1;
        one.x[0] = 0.05F;
        one.y[0] = 2.05F;
        o = rl_observation(pose, imu, start, one, grid_of(*e));
        CHECK(std::abs(o[0] - 2.0F) < 1e-5F && o[1] > 0.99F && std::abs(o[3] - 2.0F) < 1e-5F);
        Odom past = start;
        past.x = 3.05;
        o = rl_observation(pose, imu, past, along_x, grid_of(*e));
        CHECK(std::abs(o[3] - 1.0F) < 1e-5F && std::abs(o[0] - 1.0F) < 1e-5F);
        o = rl_observation(pose, imu, start, Path{}, grid_of(*e));
        CHECK(no_nan(o) && o[0] == 0 && o[2] == 1 && o[3] == 0);

        // The planners' map gives the same grid.
        const TerrainMap t = to_terrain(*e);
        const HeightGrid g = grid_of(t);
        CHECK(g.h == t.h && g.width == kElevationCells && g.resolution == t.resolution);
        // The stack's paths can have points metres apart; the driver trained on 0.1 m.
        Path sparse{};
        sparse.count = 3;
        sparse.x[1] = 1.0F;  // 1 m east
        sparse.x[2] = 1.0F;  // then 0.25 m north
        sparse.y[2] = 0.25F;
        const Path dense = densify(sparse, 0.1);
        CHECK(dense.count == 10 + 2 + 1); // 10 on the first leg, 2 on the second, the end
        CHECK(dense.x[5] == 0.5F && dense.y[5] == 0 && dense.x[11] == 1.0F &&
              std::abs(dense.y[11] - 0.125F) < 1e-6F);
        CHECK(dense.x[12] == 1.0F && dense.y[12] == 0.25F && dense.time == sparse.time);
        Path tiny{};
        tiny.count = 2;
        tiny.x[1] = 0.05F; // shorter than the spacing: one point, then the end
        CHECK(densify(tiny, 0.1).count == 2);
        Path single{};
        single.count = 1;
        single.x[0] = 3.0F;
        CHECK(densify(single, 0.1).count == 1 && densify(single, 0.1).x[0] == 3.0F);
        Path far{};
        far.count = 2;
        far.x[1] = 30.0F; // 300 points would not fit: as many as fit, then the true end
        const Path cut = densify(far, 0.1);
        CHECK(cut.count == kMaxPath && cut.x[kMaxPath - 1] == 30.0F &&
              std::abs(cut.x[kMaxPath - 2] - 0.1F * (kMaxPath - 2)) < 1e-4F);
        std::printf("rl observation ok\n");
    }
    {
        // The network file: a small hand-made one, then each way a file can be wrong.
        const std::string file = std::filesystem::temp_directory_path() /
                                 ("ihrs_mlp_" + std::to_string(::getpid()) + ".txt");
        auto write = [&](const std::string& text) { std::ofstream(file) << text; };
        auto values = [](int n, const char* v) {
            std::string joined;
            for (int k = 0; k < n; ++k) {
                joined += std::string(k ? " " : "") + v;
            }
            return joined;
        };
        // 92 inputs, mean 0, std 2, clip 10; one layer that passes inputs 0 and 1 through, plus
        // biases 0.25 and 0.
        std::string w0 = "1 " + values(kRlObservation - 1, "0");
        std::string w1 = "0 1 " + values(kRlObservation - 2, "0");
        const std::string head = "mlp 1\nobs_mean " + values(kRlObservation, "0") +
                                 "\nobs_std " + values(kRlObservation, "2") + "\nobs_clip 10\n";
        const std::string good =
            head + "layer 2 " + std::to_string(kRlObservation) + " none\n" + w0 + "\n" + w1 +
            "\n0.25 0\n";
        std::string error;
        write(good);
        auto mlp = Mlp::load(file, error);
        CHECK(mlp.has_value() && error.empty());
        std::array<float, kRlObservation> o{};
        o[0] = 1.0F;  // 0.5 after the std, + 0.25
        o[1] = -1.0F; // -0.5
        auto action = mlp->act(o);
        CHECK(std::abs(action[0] - 0.75F) < 1e-6F && std::abs(action[1] + 0.5F) < 1e-6F);
        o[0] = 100.0F; // 50, clipped to 10 at the input and to 1 at the output
        o[1] = -100.0F;
        action = mlp->act(o);
        CHECK(action[0] == 1.0F && action[1] == -1.0F);
        write("mlp 1\nlayer 2 92 tanh\n"); // no statistics, and a tanh output
        action = mlp->act(std::array<float, kRlObservation>{}); // the old one is unchanged
        CHECK(std::abs(action[0] - 0.25F) < 1e-6F);

        auto fails = [&](const std::string& text, const char* why) {
            write(text);
            error.clear();
            const auto bad = Mlp::load(file, error);
            if (bad.has_value() || error.empty()) {
                std::fprintf(stderr, "mlp: accepted a file with %s\n", why);
                std::exit(1);
            }
        };
        fails(good.substr(0, good.size() / 2), "a cut-off end");
        fails("mlp 2\n" + good.substr(6), "an unknown format");
        fails(head + "layer 2 91 none\n" + w0 + "\n" + w1 + "\n0.25 0\n", "wrong sizes");
        fails(head + "layer 3 92 none\n" + w0 + "\n" + w1 + "\n" + w1 + "\n0 0 0\n",
              "three outputs");
        fails(head + "layer 2 92 relu\n" + w0 + "\n" + w1 + "\n0.25 0\n", "an unknown activation");
        fails(head, "no layers");
        fails(good + "1 2 3\n", "numbers left over");
        std::filesystem::remove(file);
        error.clear();
        CHECK(!Mlp::load(file, error).has_value() && error.find(file) != std::string::npos);
        std::printf("mlp ok\n");
    }
}
