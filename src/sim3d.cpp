// The rover on hills, simulated by MuJoCo.
#include "rover_model.hpp"

#include <mujoco/mujoco.h>

#include <cstdio>

int main() {
    char error[1000] = "";
    mjSpec* spec = mj_parseXMLString(rover_mjcf().c_str(), nullptr, error, sizeof error);
    if (spec == nullptr) {
        std::fprintf(stderr, "sim3d: %s\n", error);
        return 1;
    }
    mjModel* model = mj_compile(spec, nullptr);
    if (model == nullptr) {
        std::fprintf(stderr, "sim3d: %s\n", mjs_getError(spec));
        return 1;
    }
    std::printf("MuJoCo %s: %ld bodies, %ld actuators\n", mj_versionString(),
                static_cast<long>(model->nbody),
                static_cast<long>(model->nu));
    mj_deleteModel(model);
    mj_deleteSpec(spec);
    return 0;
}
