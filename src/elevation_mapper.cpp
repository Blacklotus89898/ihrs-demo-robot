// Builds a height map from the 3D lidar: fuses every turn of /points into one height per
// 10 cm cell, and publishes it on /elevation every 5th turn (twice per simulated second).
#include "link.hpp"
#include "terrain_mapping.hpp"

#include <memory>

class ElevationMapper : public ihrs::core::Node {
public:
    explicit ElevationMapper(ihrs::core::NodeHandle node)
        : map_(make_elevation_map()), out_(node, "/elevation"),
          points_(node, "/points", [this](const Points& p) { add(p); }) {}

private:
    void add(const Points& p) {
        add_points(map_, p);
        if (++turns_ % 5 == 0) {
            *message_ = to_elevation(map_, p.time);
            out_.publish(*message_);
        }
    }

    perception::ElevationMap map_;
    std::unique_ptr<Elevation> message_ = std::make_unique<Elevation>(); // 100 kB: not on the stack
    long turns_ = 0;
    Output<Elevation> out_;
    Input<Points> points_;
};

int main() {
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    ElevationMapper mapper(ctx.create_node("elevation_mapper"));
    run(exec, mapper, 100);
}
