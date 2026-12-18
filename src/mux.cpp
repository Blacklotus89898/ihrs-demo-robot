// Passes on the commands of the keyboard while it keeps sending, and those of the automatic
// programs otherwise, 50 times per second; silence is measured in simulated time. Two such
// switches: speeds (/teleop or /cmd_vel_auto to /cmd_vel) and the arm (/arm_teleop or
// /arm_auto to /arm_cmd).
#include "link.hpp"
#include "robot.hpp"

#include <cstdio>
#include <optional>
#include <string>

/// Forwards the keyboard's T or the automatic one's to `out`, by pick_source().
template <typename T> class Switch {
public:
    Switch(ihrs::core::NodeHandle node, const SimTime& time, const char* out,
           const char* auto_topic, const char* teleop_topic, std::string what)
        : time_(time), what_(std::move(what)), out_(node, out),
          auto_(node, auto_topic, [this](const T& c) { auto_last_ = {c, time_.now()}; }),
          teleop_(node, teleop_topic, [this](const T& c) { teleop_last_ = {c, time_.now()}; }) {}

    void update() {
        const Source source = pick_source(age(auto_last_), age(teleop_last_));
        if (source != source_) {
            static constexpr const char* kNames[] = {"nobody", "the controller", "the keyboard"};
            std::printf("mux: %s %s\n", what_.c_str(), kNames[static_cast<int>(source)]);
            std::fflush(stdout);
            source_ = source;
        }
        if (source == Source::Teleop) {
            out_.publish(teleop_last_->command);
        } else if (source == Source::Auto) {
            out_.publish(auto_last_->command);
        } // else silence: the rover stops, the arm holds its pose
    }

private:
    struct Last {
        T command;
        double when; // simulated s
    };

    /// Simulated seconds since `last`; negative if none came yet (or no /clock).
    [[nodiscard]] double age(const std::optional<Last>& last) const {
        return last && last->when >= 0 ? time_.now() - last->when : -1;
    }

    const SimTime& time_;
    std::string what_;
    std::optional<Last> auto_last_;
    std::optional<Last> teleop_last_;
    Source source_ = Source::None;
    Output<T> out_;
    Input<T> auto_;
    Input<T> teleop_;
};

class Mux : public ihrs::core::Node {
public:
    explicit Mux(ihrs::core::NodeHandle node)
        : time_(node), drive_(node, time_, "/cmd_vel", "/cmd_vel_auto", "/teleop", "following"),
          arm_(node, time_, "/arm_cmd", "/arm_auto", "/arm_teleop", "the arm follows") {}

    void on_update(double) override {
        drive_.update();
        arm_.update();
    }

private:
    SimTime time_;
    Switch<Twist> drive_;
    Switch<ArmCommand> arm_;
};

int main() {
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    Mux mux(ctx.create_node("mux"));
    run(exec, mux, 50);
}
