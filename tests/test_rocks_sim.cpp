// Finding the loose rocks from the simulated lidar, without messaging: the rover is put at
// poses along the route and scans; the tracker must find each rock near the route within 5 cm.
#include "../src/rock_detection.hpp"
#include "../src/world3d.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <numbers>
#include <random>
#include <vector>

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::fprintf(stderr, "%s:%d: failed: %s\n", __FILE__, __LINE__, #cond);                \
            std::exit(1);                                                                          \
        }                                                                                          \
    } while (false)

namespace {

constexpr double kPi = std::numbers::pi;

struct Pose {
    double x, y, yaw;
};

/// Settles the rover at a pose, then feeds 2 lidar turns to the map and the tracker, and the
/// map to the tracker.
void look(World3d& world, perception::ElevationMap& map, RockTracker& tracker, Points& points,
          std::mt19937& random, Pose pose) {
    world.place_rover(pose.x, pose.y, pose.yaw);
    for (int k = 0; k < 40; ++k) { // 0.2 s
        world.step();
    }
    for (int turn = 0; turn < 2; ++turn) {
        for (int k = 0; k < 20; ++k) { // 0.1 s
            world.step();
        }
        world.scan(points, random);
        add_points(map, points);
        tracker.on_points(points);
    }
    auto elevation = std::make_unique<Elevation>(to_elevation(map, world.time()));
    tracker.on_elevation(*elevation);
}

/// The id of the tracked rock within 5 cm of (x, y), or -1.
int found_at(const Rocks& r, double x, double y) {
    for (int k = 0; k < r.count; ++k) {
        if (std::hypot(r.rock[k].x - x, r.rock[k].y - y) < 0.05) {
            return r.rock[k].id;
        }
    }
    return -1;
}

} // namespace

int main() {
    World3d world;
    auto map = make_elevation_map();
    RockTracker tracker;
    auto points = std::make_unique<Points>();
    std::mt19937 random(7);

    // The route, a pose every 0.2 m: moving sweeps the lidar's rings, 0.4 m apart on the
    // ground 2 m out, across rocks a single pose would miss.
    std::vector<Pose> route;
    for (int leg = 0; leg < 3; ++leg) {
        const double* from = kTerrainRoute[leg];
        const double* to = kTerrainRoute[leg + 1];
        const double length = std::hypot(to[0] - from[0], to[1] - from[1]);
        const double yaw = std::atan2(to[1] - from[1], to[0] - from[0]);
        for (double s = 0; s < length; s += 0.2) {
            route.push_back({from[0] + s / length * (to[0] - from[0]),
                             from[1] + s / length * (to[1] - from[1]), yaw});
        }
    }
    for (const Pose& pose : route) {
        look(world, map, tracker, *points, random, pose);
    }

    const Rocks found = tracker.rocks(world.time());
    const Rocks truth = world.rocks();
    int near = 0;
    int ids[kMaxRocks];
    for (int k = 0; k < truth.count; ++k) {
        const RockInfo& t = truth.rock[k];
        double closest = 1e9;
        for (const Pose& pose : route) {
            closest = std::min(closest, std::hypot(t.x - pose.x, t.y - pose.y));
        }
        ids[k] = found_at(found, t.x, t.y);
        std::printf("rock %d at (%.2f, %.2f), %.1f m from the route: %s\n", k, t.x, t.y, closest,
                    ids[k] >= 0 ? "found" : "not found");
        if (closest < 3.0) {
            ++near;
            CHECK(ids[k] >= 0);
        }
    }
    CHECK(near >= 4);
    for (int k = 0; k < found.count; ++k) { // nothing found that is not a rock
        bool real = false;
        for (int t = 0; t < truth.count; ++t) {
            real = real || std::hypot(found.rock[k].x - truth.rock[t].x,
                                      found.rock[k].y - truth.rock[t].y) < 0.05;
        }
        if (!real) {
            std::printf("not a rock: (%.2f, %.2f)\n", found.rock[k].x, found.rock[k].y);
        }
        CHECK(real);
    }

    // Rock 0 goes into the bin; seen again on the way back to it, it is
    // forgotten.
    const RockInfo zero = truth.rock[0];
    CHECK(ids[0] >= 0);
    world.place_rover(zero.x - 2.4, zero.y, 0);
    const double in_bin[3] = {-0.18, 0, 0.25};
    world.place_rock(0, in_bin);
    for (const double back : {2.4, 2.2, 2.0, 1.8, 1.6, 1.4}) {
        world.place_rover(zero.x - back, zero.y, 0); // moving the rover leaves the rock behind:
        world.place_rock(0, in_bin);                 // put it back in the bin
        look(world, map, tracker, *points, random, {zero.x - back, zero.y, 0});
    }
    const Rocks after = tracker.rocks(world.time());
    CHECK(found_at(after, zero.x, zero.y) < 0);
    CHECK(after.count == found.count - 1);
    std::printf("rocks sim ok\n");
}
