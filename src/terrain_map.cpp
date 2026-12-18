// Says where the rover can drive: slope, step and a cost per cell, from the real heights
// (/elevation_true) or from those its lidar saw (/elevation). Publishes /terrain.
// Usage: terrain_map --source truth|sensors
#include "link.hpp"
#include "terrain_mapping.hpp"

#include <cstring>
#include <memory>

class TerrainMapper : public ihrs::core::Node {
public:
    TerrainMapper(ihrs::core::NodeHandle node, const char* heights)
        : out_(node, "/terrain"),
          heights_(node, heights, [this](const Elevation& e) { pending_ = true; latest_ = e; },
                   ihrs::ipc::Start::Latest) {}

    // Not in the callback: one map takes a few ms, and only the newest matters.
    void on_update(double) override {
        if (!pending_) {
            return;
        }
        pending_ = false;
        *terrain_ = to_terrain(latest_);
        out_.publish(*terrain_);
    }

private:
    bool pending_ = false;
    Elevation latest_{};
    std::unique_ptr<TerrainMap> terrain_ = std::make_unique<TerrainMap>();
    Output<TerrainMap> out_;
    Input<Elevation> heights_;
};

int main(int argc, char** argv) {
    const char* topic = nullptr;
    if (argc == 3 && std::strcmp(argv[1], "--source") == 0) {
        topic = std::strcmp(argv[2], "truth") == 0     ? "/elevation_true"
                : std::strcmp(argv[2], "sensors") == 0 ? "/elevation"
                                                       : nullptr;
    }
    if (topic == nullptr) {
        std::cerr << "usage: terrain_map --source truth|sensors\n";
        return 2;
    }
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    // 350 kB: on the heap, and destroyed before ctx.
    const auto mapper = std::make_unique<TerrainMapper>(ctx.create_node("terrain_map"), topic);
    run(exec, *mapper, 20);
}
