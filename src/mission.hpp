#pragma once

// A mission: a list of steps the rover works through by itself (docs/design/missions.md). The
// file and the steps are plain C++ so tests can check them without the programs; mission.cpp
// runs them in the stack.

#include <cmath>
#include <cstdlib>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

enum class StepKind { DriveTo, Pick, Wait, Return };

/// The word for a step in a mission file.
inline const char* step_text(StepKind k) {
    switch (k) {
    case StepKind::DriveTo: return "drive_to";
    case StepKind::Pick: return "pick";
    case StepKind::Wait: return "wait";
    case StepKind::Return: return "return";
    }
    return "?";
}

/// One line of a mission file.
struct MissionStep {
    StepKind kind{StepKind::Wait};
    double x = 0, y = 0; // drive_to
    int rock = -1;       // pick: a rock's id, -1 the nearest
    double seconds = 0;  // wait
    int line = 0;        // in the file, from 1
};

namespace mission_detail {

/// The whole word as a finite number, or nothing.
inline std::optional<double> number(const std::string& word) {
    char* end = nullptr;
    const double v = std::strtod(word.c_str(), &end);
    if (word.empty() || *end != '\0' || !std::isfinite(v)) {
        return std::nullopt;
    }
    return v;
}

} // namespace mission_detail

/// The steps of a mission file: one per line, `#` starts a comment. On a mistake, nothing, and
/// `error` says "name:line: why".
inline std::optional<std::vector<MissionStep>>
parse_mission(const std::string& text, const std::string& name, std::string& error) {
    using mission_detail::number;
    std::vector<MissionStep> steps;
    std::istringstream lines(text);
    int line_no = 0;
    for (std::string line; std::getline(lines, line);) {
        ++line_no;
        line = line.substr(0, line.find('#'));
        std::istringstream in(line);
        std::vector<std::string> words;
        for (std::string w; in >> w;) {
            words.push_back(w);
        }
        if (words.empty()) {
            continue;
        }
        const auto fail = [&](const std::string& why) {
            error = name + ":" + std::to_string(line_no) + ": " + why;
            return std::nullopt;
        };
        MissionStep s;
        s.line = line_no;
        std::size_t wanted = 1;
        const std::string& word = words[0];
        if (word == "drive_to") {
            s.kind = StepKind::DriveTo;
            const auto x = words.size() > 1 ? number(words[1]) : std::nullopt;
            const auto y = words.size() > 2 ? number(words[2]) : std::nullopt;
            if (!x || !y) {
                return fail("drive_to needs x y");
            }
            s.x = *x;
            s.y = *y;
            wanted = 3;
        } else if (word == "pick") {
            s.kind = StepKind::Pick;
            const auto id = words.size() > 1 ? number(words[1]) : std::nullopt;
            if (words.size() > 1 && words[1] == "nearest") {
                s.rock = -1;
            } else if (id && *id >= 0 && *id == std::floor(*id) && *id < 1e6) {
                s.rock = static_cast<int>(*id);
            } else {
                return fail("pick needs 'nearest' or a rock id");
            }
            wanted = 2;
        } else if (word == "wait") {
            s.kind = StepKind::Wait;
            const auto t = words.size() > 1 ? number(words[1]) : std::nullopt;
            if (!t || !(*t > 0)) {
                return fail("wait needs seconds above 0");
            }
            s.seconds = *t;
            wanted = 2;
        } else if (word == "return") {
            s.kind = StepKind::Return;
        } else {
            return fail("unknown step '" + word + "'");
        }
        if (words.size() > wanted) {
            return fail("too many words");
        }
        steps.push_back(s);
    }
    if (steps.empty()) {
        error = name + ": no steps";
        return std::nullopt;
    }
    return steps;
}
