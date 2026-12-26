// Drawn worlds in MuJoCo: each loads, its height field is the ground make_ground() describes,
// and the rover stands level at the start. No messaging.
#include "../src/world3d.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::fprintf(stderr, "%s:%d: failed: %s\n", __FILE__, __LINE__, #cond);                \
            std::exit(1);                                                                          \
        }                                                                                          \
    } while (false)

int main() {
    constexpr double kDegree = std::numbers::pi / 180;
    for (unsigned seed = 0; seed <= 5; ++seed) {
        const Ground ground = make_ground(seed);
        World3d w(ground);
        w.check_terrain();
        while (w.time() < 2) {
            w.step();
        }
        const Pose3d p = w.pose3d();
        std::printf("seed %u: at (%.2f, %.2f, %.2f), roll %.1f, pitch %.1f degrees\n", seed, p.x,
                    p.y, p.z, p.roll / kDegree, p.pitch / kDegree);
        CHECK(std::abs(p.roll) < 10 * kDegree && std::abs(p.pitch) < 10 * kDegree);
        CHECK(std::hypot(p.x, p.y) < 0.2); // it stayed at the start
    }
    // A rock where the check looks at the ground (seed 14 drew one there): still the ground.
    Ground rocky = make_ground(0);
    rocky.rocks.push_back({-4.0, 2.5, 0.27, 0.28});
    World3d with_rock(rocky);
    with_rock.check_terrain();
    std::printf("world sim ok\n");
}
