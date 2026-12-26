// Missions without processes: the file (parse_mission) and the steps (Mission).
#include "../src/mission.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::fprintf(stderr, "%s:%d: failed: %s\n", __FILE__, __LINE__, #cond);                \
            std::exit(1);                                                                          \
        }                                                                                          \
    } while (false)

static void parse_ok() {
    std::string error;
    const auto steps = parse_mission("# a tour\n\ndrive_to 6 0.5\t# the corner\r\n"
                                     "pick nearest\npick 3\n  wait 2.5\nreturn",
                                     "m", error);
    CHECK(steps.has_value() && error.empty());
    CHECK(steps->size() == 5);
    const auto& s = *steps;
    CHECK(s[0].kind == StepKind::DriveTo && s[0].x == 6 && s[0].y == 0.5 && s[0].line == 3);
    CHECK(s[1].kind == StepKind::Pick && s[1].rock == -1 && s[1].line == 4);
    CHECK(s[2].kind == StepKind::Pick && s[2].rock == 3);
    CHECK(s[3].kind == StepKind::Wait && s[3].seconds == 2.5 && s[3].line == 6);
    CHECK(s[4].kind == StepKind::Return && s[4].line == 7);
    CHECK(std::string(step_text(StepKind::DriveTo)) == "drive_to");
    CHECK(std::string(step_text(StepKind::Return)) == "return");
}

static void parse_fails(const std::string& text, const std::string& message) {
    std::string error;
    const bool none = !parse_mission(text, "m", error).has_value();
    if (!none || error != message) {
        std::fprintf(stderr, "for '%s': got '%s', want '%s'\n", text.c_str(), error.c_str(),
                     message.c_str());
        std::exit(1);
    }
}

int main() {
    parse_ok();
    parse_fails("wait 1\nfly 2\n", "m:2: unknown step 'fly'");
    parse_fails("drive_to 6\n", "m:1: drive_to needs x y");
    parse_fails("drive_to 6 x\n", "m:1: drive_to needs x y");
    parse_fails("wait 0\n", "m:1: wait needs seconds above 0");
    parse_fails("wait nan\n", "m:1: wait needs seconds above 0");
    parse_fails("pick\n", "m:1: pick needs 'nearest' or a rock id");
    parse_fails("pick -2\n", "m:1: pick needs 'nearest' or a rock id");
    parse_fails("return now\n", "m:1: too many words");
    parse_fails("drive_to 1 2 3\n", "m:1: too many words");
    parse_fails("# nothing\n\n", "m: no steps");
    std::printf("mission parse ok\n");
}
