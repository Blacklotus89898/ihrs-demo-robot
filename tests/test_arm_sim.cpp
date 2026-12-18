// The arm, the bin and the loose rocks in the MuJoCo model, stepped directly: no messaging.
#include "../src/arm.hpp"
#include "../src/world3d.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <numbers>

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::fprintf(stderr, "%s:%d: failed: %s\n", __FILE__, __LINE__, #cond);                \
            std::exit(1);                                                                          \
        }                                                                                          \
    } while (false)

namespace {

constexpr double kDown = std::numbers::pi / 2;
constexpr double kDegree = std::numbers::pi / 180;

void run_for(World3d& w, double seconds) {
    const double end = w.time() + seconds;
    while (w.time() < end) {
        w.step();
    }
}

double tip_error(const ArmState& s, double x, double y, double z) {
    return std::hypot(s.tip[0] - x, s.tip[1] - y, s.tip[2] - z);
}

void reach() {
    World3d w;
    run_for(w, 1);
    const double targets[][3] = {{0.6, 0, -0.05}, {0.7, 0.25, 0}, {0.55, -0.2, 0.1}};
    for (const auto& t : targets) {
        w.apply_arm(*arm_reach(t[0], t[1], t[2], kDown, 0, 0.1));
        run_for(w, 4); // at most 0.8 rad/s per joint
        const double e = tip_error(w.arm_state(), t[0], t[1], t[2]);
        std::printf("reach (%.2f %.2f %.2f): %.3f m off\n", t[0], t[1], t[2], e);
        CHECK(e < 0.02);
    }
}

void holds_against_gravity() {
    World3d w;
    w.apply_arm({{0, 0, 0, 0, 0}, 0.1}); // stretched forward
    run_for(w, 5);
    const ArmState s = w.arm_state();
    for (int k = 0; k < 5; ++k) {
        std::printf("held %s: %+.4f rad\n", kArmJointNames[k], s.joint[k]);
        CHECK(std::abs(s.joint[k]) < 0.03);
    }
    double roll = 0;
    double pitch = 0;
    double yaw = 0;
    euler_of(w.data_->qpos + 3, roll, pitch, yaw);
    CHECK(std::abs(roll) < 5 * kDegree && std::abs(pitch) < 5 * kDegree);
}

void fingers() {
    World3d w;
    ArmCommand c = arm_stow();
    c.opening = kMaxOpening;
    w.apply_arm(c);
    run_for(w, 2);
    std::printf("open: %.4f m, pads %.2f %.2f N\n", w.arm_state().opening, w.arm_state().pad[0],
                w.arm_state().pad[1]);
    CHECK(std::abs(w.arm_state().opening - kMaxOpening) < 0.005);
    CHECK(w.arm_state().pad[0] < 0.5 && w.arm_state().pad[1] < 0.5);
    c.opening = 0;
    w.apply_arm(c);
    run_for(w, 2);
    std::printf("closed: %.4f m, pads %.2f %.2f N\n", w.arm_state().opening,
                w.arm_state().pad[0], w.arm_state().pad[1]);
    CHECK(w.arm_state().opening < 0.005);
    CHECK(w.arm_state().pad[0] < 0.5 && w.arm_state().pad[1] < 0.5); // fingers never touch
}

void bad_commands() {
    World3d w;
    const ArmCommand good = arm_stow();
    w.apply_arm(good);
    ArmCommand bad = good;
    bad.joint[1] = std::numeric_limits<double>::quiet_NaN();
    bad.joint[2] = std::numeric_limits<double>::infinity();
    bad.joint[0] = 10; // past the limit
    bad.opening = 1.0;
    w.apply_arm(bad);
    const double* ctrl = w.arm_target();
    CHECK(ctrl[1] == good.joint[1] && ctrl[2] == good.joint[2]);
    CHECK(ctrl[0] == kArmLimits.max.waist);
    CHECK(ctrl[5] + ctrl[6] == kMaxOpening);
}

void rocks() {
    World3d w;
    const Rocks start = w.rocks();
    CHECK(start.count == 6);
    run_for(w, 3);
    const Rocks later = w.rocks();
    CHECK(later.count == 6);
    for (int k = 0; k < later.count; ++k) {
        const RockInfo& a = start.rock[k];
        const RockInfo& b = later.rock[k];
        const double moved = std::hypot(b.x - a.x, b.y - a.y, b.z - a.z);
        std::printf("rock %d (%.2f m): moved %.3f m, in bin %d\n", b.id, b.size, moved, b.in_bin);
        CHECK(b.id == k && moved < 0.05 && b.in_bin == 0);
    }
    // Dropped into the bin, a rock counts as in it.
    w.place_rock(0, {(kBinMin[0] + kBinMax[0]) / 2, 0, kBinMin[2] + 0.05});
    run_for(w, 1);
    std::printf("rock 0 in the bin: %d\n", w.rocks().rock[0].in_bin);
    CHECK(w.rocks().rock[0].in_bin == 1);
}

/// Every rock, picked up from the ground in front, carried over the deck and dropped in the
/// bin, the way the collector will: the grip must hold through the lift and the swing.
void carries_rocks_to_bin() {
    for (int k = 0; k < static_cast<int>(sample_rocks().size()); ++k) {
        World3d w;
        run_for(w, 1);
        const double ground = -kRideHeight; // flat enough here, and the rock settles first
        w.place_rock(k, {0.6, 0, ground + 0.06});
        run_for(w, 1);
        const auto rock = w.rock_in_rover_frame(k);
        const auto go = [&](double x, double y, double z, double opening, double seconds) {
            w.apply_arm(*arm_reach(x, y, z, kDown, 0, opening));
            run_for(w, seconds);
        };
        go(rock[0], rock[1], rock[2] + 0.15, kMaxOpening, 3); // above it, open
        go(rock[0], rock[1], rock[2] - 0.01, kMaxOpening, 2); // around it
        go(rock[0], rock[1], rock[2] - 0.01, 0, 2);           // squeeze
        const ArmState held = w.arm_state();
        go(rock[0], rock[1], rock[2] + 0.2, 0, 3);            // lift
        go(0.45, 0, 0.30, 0, 3);                              // above the deck
        ArmCommand over = arm_over_bin();
        over.opening = 0;
        w.apply_arm(over);
        run_for(w, 6);
        const ArmState carried = w.arm_state();
        over.opening = kMaxOpening;
        w.apply_arm(over);
        run_for(w, 3);
        std::printf("rock %d: squeezed %.1f %.1f N at %.3f m, over the bin %.3f m, in bin %d\n",
                    k, held.pad[0], held.pad[1], held.opening, carried.opening,
                    w.rocks().rock[k].in_bin);
        CHECK(held.pad[0] > 5 && held.pad[1] > 5);
        CHECK(carried.opening > 0.02); // still holding it
        CHECK(w.rocks().rock[k].in_bin == 1);
    }
}

} // namespace

int main() {
    World3d().check_terrain();
    reach();
    holds_against_gravity();
    fingers();
    bad_commands();
    rocks();
    carries_rocks_to_bin();
    std::printf("arm sim ok\n");
}
