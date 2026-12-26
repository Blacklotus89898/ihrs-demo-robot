#pragma once

// A scenario: one unattended run of the 3D rover, and what is measured on it. The file and the
// statistics are plain C++ so tests can check them without the programs; scenario.cpp runs it.

#include "messages.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

/// What one run is: the world, the map the planners use, how fast and for how long.
struct ScenarioSpec {
    unsigned seed{0};           // the world (make_ground)
    std::string map{"sensors"}; // truth or sensors, as in run3d.sh
    double speed{4};            // times real time
    double time_limit{240};     // simulated seconds
    std::string driver{"controller"}; // controller or rl (the learned driver, rl_driver)
    std::string mission;              // a mission file instead of the route; empty: the route
};

/// The launch file's `driver` for a scenario's driver.
inline std::string driver_program(const std::string& driver) {
    return driver == "rl" ? "rl_driver" : "controller --3d";
}

inline constexpr const char* kCsvHeader =
    "seed,map,result,time_s,distance_m,climbed_m,max_roll_deg,max_pitch_deg,wins_astar,wins_prm,"
    "wins_rrt,wins_rrtstar,switches,restarts,driver,steps_done,steps_skipped,skipped_no_rock";

/// Whether a CSV's first line is this version's header (rows of other columns must not mix).
inline bool header_matches(std::string first_line) {
    if (!first_line.empty() && first_line.back() == '\r') {
        first_line.pop_back();
    }
    return first_line == kCsvHeader;
}

namespace scenario_detail {

inline std::string trim(const std::string& s) {
    const auto first = s.find_first_not_of(" \t\r");
    if (first == std::string::npos) {
        return "";
    }
    return s.substr(first, s.find_last_not_of(" \t\r") - first + 1);
}

inline double positive(const std::string& key, const std::string& value) {
    std::size_t used = 0;
    double v = 0;
    try {
        v = std::stod(value, &used);
    } catch (const std::exception&) {
        used = 0;
    }
    if (used != value.size() || !(v > 0) || !std::isfinite(v)) {
        throw std::invalid_argument(key + " must be a number above 0, not '" + value + "'");
    }
    return v;
}

inline void set(ScenarioSpec& spec, const std::string& line) {
    const auto eq = line.find('=');
    if (eq == std::string::npos) {
        throw std::invalid_argument("not key = value: '" + line + "'");
    }
    const std::string key = trim(line.substr(0, eq));
    const std::string value = trim(line.substr(eq + 1));
    if (key == "seed") {
        const bool digits = !value.empty() && value.size() <= 9 &&
                            std::all_of(value.begin(), value.end(),
                                        [](unsigned char c) { return std::isdigit(c) != 0; });
        if (!digits) {
            throw std::invalid_argument("seed must be a whole number, not '" + value + "'");
        }
        spec.seed = static_cast<unsigned>(std::stoul(value));
    } else if (key == "map") {
        if (value != "truth" && value != "sensors") {
            throw std::invalid_argument("map must be truth or sensors, not '" + value + "'");
        }
        spec.map = value;
    } else if (key == "driver") {
        if (value != "controller" && value != "rl") {
            throw std::invalid_argument("driver must be controller or rl, not '" + value + "'");
        }
        spec.driver = value;
    } else if (key == "mission") {
        if (value.empty()) {
            throw std::invalid_argument("mission needs a file");
        }
        spec.mission = value;
    } else if (key == "speed") {
        spec.speed = positive(key, value);
    } else if (key == "time_limit") {
        spec.time_limit = positive(key, value);
    } else {
        throw std::invalid_argument("unknown key '" + key + "'");
    }
}

} // namespace scenario_detail

/// Reads a scenario file's text (key = value lines, # comments), then the overrides
/// ("key=value", from the command line), which win. Throws std::invalid_argument naming the
/// line or the key that is wrong.
inline ScenarioSpec parse_scenario(const std::string& text,
                                   const std::vector<std::string>& overrides) {
    ScenarioSpec spec;
    std::istringstream lines(text);
    for (std::string line; std::getline(lines, line);) {
        line = scenario_detail::trim(line.substr(0, line.find('#')));
        if (!line.empty()) {
            scenario_detail::set(spec, line);
        }
    }
    for (const std::string& o : overrides) {
        scenario_detail::set(spec, o);
    }
    return spec;
}

/// What is measured on a run, from the topics: fed each message as it comes.
class RunStats {
public:
    void pose(const Pose3d& p) {
        if (last_) {
            distance_ += std::hypot(p.x - last_->x, p.y - last_->y);
            climbed_ += std::max(0.0, p.z - last_->z);
        }
        max_roll_ = std::max(max_roll_, std::abs(p.roll));
        max_pitch_ = std::max(max_pitch_, std::abs(p.pitch));
        last_ = p;
    }

    void goal(const Goal& g) { laps_ = std::max(laps_, g.lap); }

    /// The arbiter decides up to 20 times a second: a win is one decision won.
    void decision(const Decision& d) {
        if (d.winner < 0 || d.winner >= kPlanners) {
            return; // no path: nobody won
        }
        ++wins_[d.winner];
        if (winner_ >= 0 && d.winner != winner_) {
            ++switches_;
        }
        winner_ = d.winner;
    }

    void restarted() { ++restarts_; }

    /// The run is a mission: its status ends it (done, mission_failed), not a lap.
    void expect_mission() { mission_ = true; }
    void mission(const MissionStatus& m) {
        const auto state = static_cast<MissionState>(m.state);
        steps_done_ = state == MissionState::Done ? m.steps : std::max(0, m.step - 1);
        steps_skipped_ = m.skipped;
        skipped_no_rock_ = m.no_rock;
        mission_state_ = state;
    }

    /// How the run ended, or nothing while it goes on: tipped (30 degrees of roll or pitch),
    /// reached (one lap done), with a mission done or mission_failed (it gave up: a time limit,
    /// or tipping), or timeout (past the limit, in simulated seconds).
    [[nodiscard]] std::optional<std::string> result(double sim_time, double time_limit) const {
        if (std::max(max_roll_, max_pitch_) >= kTipped) {
            return "tipped";
        }
        if (mission_) {
            if (mission_state_ == MissionState::Done) {
                return "done";
            }
            if (mission_state_ == MissionState::Failed) {
                return "mission_failed";
            }
        } else if (laps_ >= 1) {
            return "reached";
        }
        if (sim_time > time_limit) {
            return "timeout";
        }
        return std::nullopt;
    }

    [[nodiscard]] double distance() const { return distance_; }
    [[nodiscard]] double climbed() const { return climbed_; }
    [[nodiscard]] double max_roll_deg() const { return max_roll_ * 180 / std::numbers::pi; }
    [[nodiscard]] double max_pitch_deg() const { return max_pitch_ * 180 / std::numbers::pi; }
    [[nodiscard]] int wins(int planner) const { return wins_[planner]; }
    [[nodiscard]] int switches() const { return switches_; }
    [[nodiscard]] int restarts() const { return restarts_; }

    /// One line of the CSV (kCsvHeader), without the newline.
    [[nodiscard]] std::string csv_row(const ScenarioSpec& spec, const std::string& result,
                                      double sim_time) const {
        char row[256];
        std::snprintf(row, sizeof row,
                      "%u,%s,%s,%.1f,%.2f,%.2f,%.1f,%.1f,%d,%d,%d,%d,%d,%d,%s,%d,%d,%d", spec.seed,
                      spec.map.c_str(), result.c_str(), sim_time, distance_, climbed_,
                      max_roll_deg(), max_pitch_deg(), wins_[kAStar], wins_[kPrm], wins_[kRrt],
                      wins_[kRrtStar], switches_, restarts_, spec.driver.c_str(), steps_done_,
                      steps_skipped_, skipped_no_rock_);
        return row;
    }

private:
    static constexpr double kTipped = 30 * std::numbers::pi / 180;
    std::optional<Pose3d> last_;
    double distance_ = 0;
    double climbed_ = 0;
    double max_roll_ = 0;
    double max_pitch_ = 0;
    int laps_ = 0;
    int wins_[kPlanners]{};
    int winner_ = -1;
    int switches_ = 0;
    int restarts_ = 0;
    bool mission_ = false;
    MissionState mission_state_ = MissionState::Running;
    int steps_done_ = 0;
    int steps_skipped_ = 0;
    int skipped_no_rock_ = 0;
};
