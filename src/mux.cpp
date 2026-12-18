// Passes on the speed commands of the keyboard (/teleop) while it keeps sending, and
// those of the controller (/cmd_vel_auto) otherwise, 50 times per second. Silence is
// measured in simulated time.
#include "link.hpp"
#include "robot.hpp"

#include <cstdio>
#include <optional>

class Mux : public ihrs::core::Node {
public:
    explicit Mux(ihrs::core::NodeHandle node)
        : time_(node), cmd_(node, "/cmd_vel"),
          auto_(node, "/cmd_vel_auto", [this](const Twist& t) { auto_last_ = {t, time_.now()}; }),
          teleop_(node, "/teleop", [this](const Twist& t) { teleop_last_ = {t, time_.now()}; }) {}

    void on_update(double) override {
        const Source source = pick_source(age(auto_last_), age(teleop_last_));
        if (source != source_) {
            static constexpr const char* kNames[] = {"nobody", "the controller", "the keyboard"};
            std::printf("mux: following %s\n", kNames[static_cast<int>(source)]);
            std::fflush(stdout);
            source_ = source;
        }
        if (source == Source::Teleop) {
            cmd_.publish(teleop_last_->command);
        } else if (source == Source::Auto) {
            cmd_.publish(auto_last_->command);
        } // else silence: the simulator stops the robot
    }

private:
    struct Last {
        Twist command;
        double when; // simulated s
    };

    /// Simulated seconds since `last`; negative if none came yet (or no /clock).
    [[nodiscard]] double age(const std::optional<Last>& last) const {
        return last && last->when >= 0 ? time_.now() - last->when : -1;
    }

    std::optional<Last> auto_last_;
    std::optional<Last> teleop_last_;
    Source source_ = Source::None;
    SimTime time_;
    Output<Twist> cmd_;
    Input<Twist> auto_;
    Input<Twist> teleop_;
};

int main() {
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    Mux mux(ctx.create_node("mux"));
    run(exec, mux, 50);
}
