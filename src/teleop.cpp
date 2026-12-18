// Drives the robot from the keyboard: publishes /teleop 20 times per second while in
// control. The mux then follows it instead of the controller. Also pauses the simulator
// and changes its speed, through /sim_speed.
#include "link.hpp"
#include "robot.hpp"

#include <algorithm>
#include <memory>
#include <cstdio>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

constexpr const char* kHelp =
    "w/s or up/down: faster/slower   a/d or left/right: turn   space: stop\n"
    "t: take or give back control    q or Ctrl+C: quit\n"
    "p: pause or resume the simulator   + or -: run it faster or slower\n";

/// Puts the terminal in a mode that delivers keys at once, without echo, and back.
class RawTerminal {
public:
    RawTerminal() {
        ok_ = ::tcgetattr(STDIN_FILENO, &saved_) == 0;
        if (ok_) {
            termios raw = saved_;
            raw.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO); // Ctrl+C still signals
            raw.c_cc[VMIN] = 0;
            raw.c_cc[VTIME] = 0;
            ::tcsetattr(STDIN_FILENO, TCSANOW, &raw);
        }
    }
    ~RawTerminal() {
        if (ok_) {
            ::tcsetattr(STDIN_FILENO, TCSANOW, &saved_);
        }
    }
    RawTerminal(const RawTerminal&) = delete;
    RawTerminal& operator=(const RawTerminal&) = delete;

    /// The next key, or 0 if none is waiting. Arrow keys come as 'w', 's', 'a', 'd'.
    static char key() {
        pollfd in{STDIN_FILENO, POLLIN, 0};
        char c = 0;
        if (::poll(&in, 1, 0) != 1 || ::read(STDIN_FILENO, &c, 1) != 1) {
            return 0;
        }
        if (c != '\x1b') {
            return c;
        }
        char seq[2] = {};
        if (::read(STDIN_FILENO, seq, 2) != 2 || seq[0] != '[') {
            return 0;
        }
        switch (seq[1]) {
        case 'A': return 'w';
        case 'B': return 's';
        case 'C': return 'd';
        case 'D': return 'a';
        default: return 0;
        }
    }

private:
    termios saved_{};
    bool ok_ = false;
};

class Teleop : public ihrs::core::Node {
public:
    Teleop(ihrs::core::NodeHandle node, ihrs::core::Executor& exec)
        : exec_(exec), node_(node), time_(node), cmd_(node, "/teleop") {}

    void on_update(double) override {
        for (char k = RawTerminal::key(); k != 0; k = RawTerminal::key()) {
            handle(k);
        }
        if (in_control_) {
            cmd_.publish(command_);
        }
        char sim[32] = "no simulator";
        if (time_.now() >= 0) {
            std::snprintf(sim, sizeof sim, time_.speed() == 0 ? "sim %.1f s PAUSED" : "sim %.1f s x%g",
                          time_.now(), time_.speed());
        }
        std::printf("\r%-10s speed %+.1f m/s  turn %+.1f rad/s  %-20s",
                    in_control_ ? "DRIVING" : "watching", command_.speed, command_.turn_rate, sim);
        std::fflush(stdout);
    }

private:
    static constexpr double kSpeedStep = 0.1;
    static constexpr double kTurnStep = 0.3;
    static constexpr double kMaxTurn = 3.0;

    void handle(char key) {
        switch (key) {
        case 'w': command_.speed += kSpeedStep; break;
        case 's': command_.speed -= kSpeedStep; break;
        case 'a': command_.turn_rate += kTurnStep; break;
        case 'd': command_.turn_rate -= kTurnStep; break;
        case ' ': command_ = {}; break;
        case 't':
            in_control_ = !in_control_;
            command_ = {}; // never resume with an old command
            break;
        case 'p': set_sim_speed(paused_ ? resume_speed_ : 0.0); break;
        case '+':
        case '=': set_sim_speed(std::min(4.0, (paused_ ? resume_speed_ : speed_) * 2)); break;
        case '-': set_sim_speed(std::max(0.25, (paused_ ? resume_speed_ : speed_) / 2)); break;
        case 'q': exec_.stop(); break;
        default: break;
        }
        command_.speed = std::clamp(command_.speed, -kMaxWheelSpeed, kMaxWheelSpeed);
        command_.turn_rate = std::clamp(command_.turn_rate, -kMaxTurn, kMaxTurn);
    }

    /// Publishes the speed; a simulator started later reads the latest one. The topic is
    /// only created at the first press: until then `ihrs topic pub /sim_speed`
    /// may set it instead.
    void set_sim_speed(double speed) {
        if (!speed_out_) {
            speed_out_ = std::make_unique<Output<SimSpeed>>(node_, "/sim_speed");
        }
        paused_ = speed == 0;
        if (!paused_) {
            resume_speed_ = speed;
        }
        speed_ = speed;
        speed_out_->publish({speed});
    }

    ihrs::core::Executor& exec_;
    ihrs::core::NodeHandle node_;
    SimTime time_;
    std::unique_ptr<Output<SimSpeed>> speed_out_;
    double speed_ = 1.0;
    double resume_speed_ = 1.0;
    bool paused_ = false;
    Twist command_;
    bool in_control_ = false; // press t to drive
    Output<Twist> cmd_;
};

int main() {
    std::printf("%s", kHelp);
    const RawTerminal terminal;
    ihrs::core::Context ctx;
    ihrs::core::Executor exec(ctx);
    Teleop teleop(ctx.create_node("teleop"), exec);
    run(exec, teleop, 20);
    std::printf("\n");
}
