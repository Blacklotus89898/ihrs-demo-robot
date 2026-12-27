// Works through a mission file (src/mission.hpp, docs/design/missions.md) in place of
// `planner --3d`: publishes /goal, asks the collector for rocks with /collect (or /carry) and
// follows its /detour, 20 times per second. Prints each step; status on /mission_status.
// Pause, resume and abort with /mission_cmd 1, 2 or 3. When the mission ends it stays and
// holds the rover there.
// Usage: mission <file>
#include <ihrs/core/log.hpp>
#include "link.hpp"
#include "mission.hpp"

#include <cstdio>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <utility>

class MissionNode : public ihrs::core::Node {
public:
    MissionNode(ihrs::core::NodeHandle node, std::vector<MissionStep> steps)
        : mission_(std::move(steps)), goal_(node, "/goal"), collect_(node, "/collect"),
          carry_(node, "/carry"),
          status_(node, "/mission_status"),
          odom_(node, "/odom",
                [this](const Odom& o) {
                    in_.odom = o;
                    in_.time = o.time;
                    heard_odom_ = true;
                }),
          pose_(node, "/pose3d", [this](const Pose3d& p) { in_.pose = p; }),
          collector_(node, "/collector", [this](const CollectorState& c) { in_.collector = c; }),
          detour_(node, "/detour", [this](const Detour& d) { in_.detour = d; },
                  ihrs::ipc::Start::Latest),
          // Latest: `ihrs topic pub --count 1` may be gone before this reads the segment.
          terrain_in_(node, "/terrain",
                      [this](const TerrainMap& m) {
                          terrain_ = terrain_of(m);
                          in_.reachable = [this](Vector2 p) {
                              return reachable_goal(*terrain_, p);
                          };
                      },
                      ihrs::ipc::Start::Latest),
          command_(node, "/mission_cmd", [this](const double& c) { in_.command = c; },
                   ihrs::ipc::Start::Latest) {}

    void on_update(double) override {
        if (!heard_odom_) {
            return; // where it starts is where `return` goes: wait to know it
        }
        const MissionOutput out = mission_.step(in_);
        in_.command.reset();
        std::istringstream lines(out.say); // one log line each
        for (std::string line; std::getline(lines, line);) {
            ihrs::core::log::info("%s", line.c_str());
        }
        if (out.goal) {
            goal_.publish(*out.goal);
        }
        if (out.carry) {
            carry_.publish(*out.carry);
        }
        if (out.collect) {
            collect_.publish(*out.collect);
        }
        status_.publish(mission_.status(in_.time));
    }

private:
    Mission mission_;
    MissionInput in_;
    bool heard_odom_ = false;
    Output<Goal> goal_;
    Output<double> collect_;
    Output<CarryRequest> carry_;
    Output<MissionStatus> status_;
    Input<Odom> odom_;
    Input<Pose3d> pose_;
    Input<CollectorState> collector_;
    Input<Detour> detour_;
    std::optional<Terrain> terrain_;
    Input<TerrainMap> terrain_in_;
    Input<double> command_;
};

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: mission <file>\n");
        return 2;
    }
    std::ifstream file(argv[1]);
    if (!file) {
        std::fprintf(stderr, "%s: cannot read it\n", argv[1]);
        return 2;
    }
    std::stringstream text;
    text << file.rdbuf();
    std::string error;
    auto steps = parse_mission(text.str(), argv[1], error);
    if (!steps) {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 2;
    }
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    MissionNode node(ctx.create_node("mission"), std::move(*steps));
    run(exec, node, 20);
}
