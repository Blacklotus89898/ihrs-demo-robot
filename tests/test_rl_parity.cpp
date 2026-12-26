// The learned driver's observation, built in C++ from the inputs Python saved, must equal what
// Python built (training/make_parity.py): the network is trained on one and runs on the other.
// Usage: test_rl_parity <tests/data/rl_parity.txt>
#include "../src/rl_observation.hpp"
#include "../src/terrain.hpp"
#include "../src/terrain_mapping.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: test_rl_parity <rl_parity.txt>\n");
        return 2;
    }
    std::ifstream in(argv[1]);
    int cases = 0;
    if (!(in >> cases) || cases <= 0) {
        std::fprintf(stderr, "%s: no cases\n", argv[1]);
        return 1;
    }
    const std::unique_ptr<Elevation> heights = true_elevation(make_ground(0));
    int bad = 0;
    for (int c = 0; c < cases; ++c) {
        Pose3d pose{};
        Imu3d imu{};
        Odom odom{};
        Path path{};
        in >> pose.x >> pose.y >> pose.z >> pose.roll >> pose.pitch >> pose.yaw >> imu.gyro[0] >>
            imu.gyro[1] >> imu.gyro[2] >> odom.speed >> odom.turn_rate >> path.count;
        if (!in || path.count < 0 || path.count > kMaxPath) {
            std::fprintf(stderr, "case %d: unreadable inputs\n", c);
            return 1;
        }
        for (int k = 0; k < path.count; ++k) {
            in >> path.x[k] >> path.y[k];
        }
        odom.x = pose.x;
        odom.y = pose.y;
        odom.theta = pose.yaw;
        const auto o = rl_observation(pose, imu, odom, path, grid_of(*heights));
        for (int k = 0; k < kRlObservation; ++k) {
            float expected = 0;
            if (!(in >> expected)) {
                std::fprintf(stderr, "case %d: unreadable value %d\n", c, k);
                return 1;
            }
            const float got = o[static_cast<std::size_t>(k)];
            if (!(std::abs(got - expected) <= 1e-5F)) {
                std::fprintf(stderr, "case %d, value %d: C++ %.9g, Python %.9g\n", c, k, got,
                             expected);
                ++bad;
            }
        }
    }
    if (bad > 0) {
        return 1;
    }
    std::printf("rl parity ok: %d cases\n", cases);
}
