// Collects rocks into the bin on the rover's deck: on /collect (a rock's id, or -1 for the
// nearest), or by itself with --auto (the nearest rock near the route ahead). On /carry (rock,
// x, y) it picks the rock the same way and sets it down at (x, y) instead. Drives there with
// a /detour the planner follows, to a free place beside the rock by /terrain, then works the
// arm through /arm_auto (the mux passes it on in arm auto mode). Publishes /collector (what it
// is doing) and prints each step.
// Usage: collector [--auto]
#include <ihrs/core/log.hpp>
#include "collector.hpp"
#include "link.hpp"
#include "planning.hpp"

#include <cstdio>
#include <cstring>
#include <memory>
#include <optional>
#include <sstream>
#include <string>

class CollectorNode : public ihrs::core::Node {
public:
    CollectorNode(ihrs::core::NodeHandle node, bool automatic)
        : arm_(node, "/arm_auto"), detour_(node, "/detour"), state_(node, "/collector"),
          pose_(node, "/pose3d", [this](const Pose3d& p) {
              in_->pose = p;
              heard_pose_ = true;
          }),
          odom_(node, "/odom",
                [this](const Odom& o) {
                    in_->odom = o;
                    in_->time = o.time;
                    heard_odom_ = true;
                }),
          arm_state_(node, "/arm_state", [this](const ArmState& a) {
                         in_->arm = a;
                         heard_arm_ = true;
                     }),
          // Latest: a /collect sent right after start finds the rocks already known.
          rocks_(node, "/rocks",
                 [this](const Rocks& r) {
                     in_->rocks = r;
                     heard_rocks_ = true;
                 },
                 ihrs::ipc::Start::Latest),
          goal_(node, "/goal",
                [this](const Goal& g) {
                    if (g.waypoint < kDetourWaypoint) {
                        in_->route_goal = g; // the route's, not our own detour's
                    }
                },
                ihrs::ipc::Start::Latest),
          // Latest: `ihrs topic pub --count 1` may be gone before this reads the segment.
          terrain_in_(node, "/terrain",
                      [this](const TerrainMap& m) {
                          terrain_ = terrain_of(m);
                          in_->area = std::array<double, 4>{
                              m.origin_x, m.origin_y, m.origin_x + m.width * m.resolution,
                              m.origin_y + m.height * m.resolution};
                      },
                      ihrs::ipc::Start::Latest),
          collect_(node, "/collect", [this](const double& id) { in_->request = id; },
                   ihrs::ipc::Start::Latest),
          carry_(node, "/carry", [this](const CarryRequest& c) { in_->carry = c; },
                 ihrs::ipc::Start::Latest) {
        in_->automatic = automatic;
        // Where no path ends, by the planners' map; anywhere until the first map.
        in_->blocked = [this](double x, double y) {
            return terrain_ && terrain_->cell_blocked(terrain_->col(x), terrain_->row(y));
        };
    }

    void on_update(double) override {
        // Until the rover, its arm and the rocks are known, a /collect waits.
        if (!heard_pose_ || !heard_odom_ || !heard_arm_ || !heard_rocks_) {
            if ((in_->request || in_->carry) && !said_waiting_) {
                ihrs::core::log::info("waiting for%s%s%s%s before /collect or /carry",
                                      heard_pose_ ? "" : " /pose3d", heard_odom_ ? "" : " /odom",
                                      heard_arm_ ? "" : " /arm_state",
                                      heard_rocks_ ? "" : " /rocks");
                said_waiting_ = true;
            }
            state_.publish(collector_.state(in_->time));
            return;
        }
        const CollectorOutput out = collector_.step(*in_);
        in_->request.reset();
        in_->carry.reset();
        if (!out.say.empty()) {
            std::istringstream lines(out.say); // one log line each
            for (std::string line; std::getline(lines, line);) {
                ihrs::core::log::info("%s", line.c_str());
            }
        }
        if (out.arm) {
            arm_.publish(*out.arm);
        }
        if (out.detour) {
            last_detour_ = *out.detour;
        }
        detour_.publish(last_detour_); // each time: a planner started later gets it too
        state_.publish(collector_.state(in_->time));
    }

private:
    Collector collector_;
    Detour last_detour_{};
    bool heard_pose_ = false;
    bool heard_odom_ = false;
    bool heard_arm_ = false;
    bool heard_rocks_ = false;
    bool said_waiting_ = false;
    std::optional<Terrain> terrain_;
    std::unique_ptr<CollectorInput> in_ = std::make_unique<CollectorInput>(); // /rocks: 2 kB
    Output<ArmCommand> arm_;
    Output<Detour> detour_;
    Output<CollectorState> state_;
    Input<Pose3d> pose_;
    Input<Odom> odom_;
    Input<ArmState> arm_state_;
    Input<Rocks> rocks_;
    Input<Goal> goal_;
    Input<TerrainMap> terrain_in_;
    Input<double> collect_;
    Input<CarryRequest> carry_;
};

int main(int argc, char** argv) {
    const bool automatic = argc == 2 && std::strcmp(argv[1], "--auto") == 0;
    if (argc > 2 || (argc == 2 && !automatic)) {
        std::fprintf(stderr, "usage: collector [--auto]\n");
        return 2;
    }
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    // On the heap, and destroyed before ctx.
    auto collector = std::make_unique<CollectorNode>(ctx.create_node("collector"), automatic);
    run(exec, *collector, 50);
}
