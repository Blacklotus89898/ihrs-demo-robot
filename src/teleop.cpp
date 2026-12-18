// Drives the robot from the keyboard: publishes /teleop 20 times per second while in
// control. The mux then follows it instead of the controller.
#include "link.hpp"
#include "robot.hpp"

#include <algorithm>
#include <cstdio>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

constexpr const char* kHelp =
    "w/s or up/down: faster/slower   a/d or left/right: turn   space: stop\n"
    "t: take or give back control    q or Ctrl+C: quit\n";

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
        : exec_(exec), cmd_(node, "/teleop") {}

    void on_update(double) override {
        for (char k = RawTerminal::key(); k != 0; k = RawTerminal::key()) {
            handle(k);
        }
        if (in_control_) {
            cmd_.publish(command_);
        }
        std::printf("\r%-10s speed %+.1f m/s  turn %+.1f rad/s  ",
                    in_control_ ? "DRIVING" : "watching", command_.speed, command_.turn_rate);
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
        case 'q': exec_.stop(); break;
        default: break;
        }
        command_.speed = std::clamp(command_.speed, -kMaxWheelSpeed, kMaxWheelSpeed);
        command_.turn_rate = std::clamp(command_.turn_rate, -kMaxTurn, kMaxTurn);
    }

    ihrs::core::Executor& exec_;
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
