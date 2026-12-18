#include "../src/robot.hpp"

#include <cstdio>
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
}
