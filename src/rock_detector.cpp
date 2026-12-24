// Says where the loose rocks are: from the simulator's truth (/rocks_true, minus those in the
// bin) or from the lidar (/elevation and /points, see RockTracker; and /collector, to forget a
// rock as soon as it is collected). Publishes /rocks, and prints each rock it finds and each it
// forgets.
// Usage: rock_detector --source truth|sensors
#include "link.hpp"
#include "rock_detection.hpp"

#include <cstdio>
#include <cstring>
#include <memory>
#include <optional>
#include <set>

/// Prints the rocks that appear in and disappear from the list.
class RockLog {
public:
    void update(const Rocks& r) {
        std::set<int> now;
        for (int k = 0; k < std::clamp(r.count, 0, kMaxRocks); ++k) {
            const RockInfo& rock = r.rock[k];
            now.insert(rock.id);
            if (known_.count(rock.id) == 0) {
                std::printf("rock_detector: rock %d at (%.2f, %.2f), %.2f m\n", rock.id, rock.x,
                            rock.y, rock.size);
            }
        }
        for (const int id : known_) {
            if (now.count(id) == 0) {
                std::printf("rock_detector: rock %d gone\n", id);
            }
        }
        std::fflush(stdout);
        known_ = std::move(now);
    }

private:
    std::set<int> known_;
};

/// truth: passes /rocks_true on without the rocks in the bin.
class FromTruth : public ihrs::core::Node {
public:
    explicit FromTruth(ihrs::core::NodeHandle node)
        : out_(node, "/rocks"), truth_(node, "/rocks_true", [this](const Rocks& t) {
              const Rocks r = rocks_from_truth(t);
              log_.update(r);
              out_.publish(r);
          }) {}

private:
    RockLog log_;
    Output<Rocks> out_;
    Input<Rocks> truth_;
};

/// sensors: tracks rocks from the height map and the lidar turns; publishes after each map.
class FromSensors : public ihrs::core::Node {
public:
    explicit FromSensors(ihrs::core::NodeHandle node)
        : out_(node, "/rocks"),
          heights_(node, "/elevation",
                   [this](const Elevation& e) {
                       pending_ = true;
                       *latest_ = e;
                   },
                   ihrs::ipc::Start::Latest),
          points_(node, "/points",
                  [this](const Points& p) {
                      tracker_.on_points(p);
                      time_ = p.time;
                  }),
          collector_(node, "/collector", [this](const CollectorState& c) {
              if (const auto id = watch_.update(c)) {
                  std::printf("rock_detector: forgetting rock %d: collected\n", *id);
                  std::fflush(stdout);
                  tracker_.forget(*id);
                  pending_ = true; // publish without it at once
              }
          }) {}

    // Not in the callback: the ground level of a whole map takes some ms; only the newest
    // map matters.
    void on_update(double) override {
        if (!pending_) {
            return;
        }
        pending_ = false;
        tracker_.on_elevation(*latest_);
        const Rocks r = tracker_.rocks(time_);
        log_.update(r);
        out_.publish(r);
    }

private:
    RockTracker tracker_;
    RockLog log_;
    bool pending_ = false;
    double time_ = 0;
    CollectedWatch watch_;
    std::unique_ptr<Elevation> latest_ = std::make_unique<Elevation>(); // 100 kB
    Output<Rocks> out_;
    Input<Elevation> heights_;
    Input<Points> points_;
    Input<CollectorState> collector_;
};

int main(int argc, char** argv) {
    std::optional<bool> truth;
    if (argc == 3 && std::strcmp(argv[1], "--source") == 0) {
        if (std::strcmp(argv[2], "truth") == 0) {
            truth = true;
        } else if (std::strcmp(argv[2], "sensors") == 0) {
            truth = false;
        }
    }
    if (!truth) {
        std::fprintf(stderr, "usage: rock_detector --source truth|sensors\n");
        return 2;
    }
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    // On the heap, and destroyed before ctx.
    std::unique_ptr<ihrs::core::Node> detector;
    if (*truth) {
        detector = std::make_unique<FromTruth>(ctx.create_node("rock_detector"));
    } else {
        detector = std::make_unique<FromSensors>(ctx.create_node("rock_detector"));
    }
    run(exec, *detector, 20);
}
