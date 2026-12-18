// Builds a map of the room from the lidar's scans, and publishes it twice per second.
#include "link.hpp"
#include "mapping.hpp"

class Mapper : public ihrs::core::Node {
public:
    explicit Mapper(ihrs::core::NodeHandle node)
        // The room does not change and scans carry their pose, so the map stays valid
        // when the simulator restarts.
        : map_(node, "/map"), scan_(node, "/scan", [this](const Scan& s) {
              last_time_ = s.time;
              add_scan(grid_, s);
          }) {}

    void on_update(double) override { map_.publish(to_map(grid_, last_time_)); }

private:
    OccupancyGrid grid_ = make_grid();
    double last_time_ = 0;
    Output<Map> map_;
    Input<Scan> scan_;
};

int main() {
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    Mapper mapper(ctx.create_node("mapper"));
    run(exec, mapper, 2);
}
