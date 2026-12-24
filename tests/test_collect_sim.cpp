// A pickup in the simulator, without messaging: the rover parked by a rock, the collector's
// arm commands applied to World3d each 5 ms step, until the rock is in the bin.
#include "../src/collector.hpp"
#include "../src/world3d.hpp"

#include <cstdio>
#include <cstdlib>
#include <memory>

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::fprintf(stderr, "%s:%d: failed: %s\n", __FILE__, __LINE__, #cond);                \
            std::exit(1);                                                                          \
        }                                                                                          \
    } while (false)

namespace {

/// Rock k put 0.5 m ahead of the rover and collected; `near` and `side` shift the place the
/// collector is told, towards the rover and sideways, as the lidar's place can be (it sees the
/// near face, so its place leans towards the rover). Returns the collector's final state.
CollectorState collect(int k, double near, double side) {
    World3d world;
    for (int s = 0; s < 200; ++s) { // the rover settles
        world.step();
    }
    const double ahead[3] = {0.5, 0, -kRideHeight + 0.06};
    world.place_rock(k, ahead);
    for (int s = 0; s < 200; ++s) { // the rock settles
        world.step();
    }
    Collector collector;
    auto in = std::make_unique<CollectorInput>();
    in->request = k;
    for (int s = 0; s < 60 * 200; ++s) {
        in->time = world.time();
        in->pose = world.pose3d();
        in->odom = world.odom();
        in->arm = world.arm_state();
        in->rocks = world.rocks();
        in->rocks.rock[k].x -= static_cast<float>(near); // the rover faces +x
        in->rocks.rock[k].y += static_cast<float>(side);
        const CollectorOutput out = collector.step(*in);
        in->request.reset();
        if (!out.say.empty()) {
            std::printf("%6.2f %s\n", world.time(), out.say.c_str());
        }
        if (out.arm) {
            world.apply_arm(*out.arm);
        }
        world.step();
        if (s > 0 && collector.state(0).state == static_cast<int>(Step::Idle)) {
            break;
        }
    }
    const CollectorState st = collector.state(world.time());
    const int in_bin = world.rocks().rock[k].in_bin;
    std::printf("rock %d (told %.2f m near, %.2f m aside): collected %d, failed %d, tries %d, "
                "in bin %d\n",
                k, near, side, st.collected, st.failed, st.tries, in_bin);
    CHECK(in_bin == 1);
    return st;
}

} // namespace

int main() {
    for (const int k : {0, 2, 3}) { // 8, 6 and 12 cm
        CHECK(collect(k, 0, 0).collected == 1);
    }
    CHECK(collect(0, 0, 0.03).collected == 1);
    // Told 3 cm too near: the fingers would close behind its centre and push it away.
    for (const int k : {0, 2}) {
        CHECK(collect(k, 0.03, 0).collected == 1);
    }
    std::printf("collect sim ok\n");
}
