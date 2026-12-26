// The learned driver's observation, built in C++ from the inputs Python saved, must equal what
// Python built (training/make_parity.py): the network is trained on one and runs on the other.
// Then the network: the actions src/mlp.hpp gives must equal export.py's, for the same file.
// Usage: test_rl_parity <tests/data/rl_parity.txt> <repository root>
#include "../src/mlp.hpp"
#include "../src/rl_observation.hpp"
#include "../src/terrain.hpp"
#include "../src/terrain_mapping.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <string>

int main(int argc, char** argv) {
    if (argc != 3) {
        std::fprintf(stderr, "usage: test_rl_parity <rl_parity.txt> <repository root>\n");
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

    std::string tag;
    std::string policy_file;
    int network_cases = 0;
    if (!(in >> tag >> policy_file >> network_cases) || tag != "network" || network_cases <= 0) {
        std::fprintf(stderr, "no network cases after the observations\n");
        return 1;
    }
    std::string error;
    const auto mlp = Mlp::load(std::string(argv[2]) + "/" + policy_file, error);
    if (!mlp) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    for (int c = 0; c < network_cases; ++c) {
        std::array<float, kRlObservation> o{};
        float expected[2] = {};
        for (float& v : o) {
            in >> v;
        }
        in >> expected[0] >> expected[1];
        if (!in) {
            std::fprintf(stderr, "network case %d: unreadable\n", c);
            return 1;
        }
        const auto a = mlp->act(o);
        for (int k = 0; k < 2; ++k) {
            if (!(std::abs(a[static_cast<std::size_t>(k)] - expected[k]) <= 1e-5F)) {
                std::fprintf(stderr, "network case %d, action %d: C++ %.9g, Python %.9g\n", c, k,
                             a[static_cast<std::size_t>(k)], expected[k]);
                ++bad;
            }
        }
    }
    if (bad > 0) {
        return 1;
    }
    std::printf("rl parity ok: %d observation and %d network cases\n", cases, network_cases);
}
