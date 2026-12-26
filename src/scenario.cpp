// Runs the 3D rover once, unattended, and writes down how it went: starts the whole stack
// (launch/rover3d.launch, through `ihrs launch`) on the scenario's world, watches the topics,
// ends the run when the rover has done its lap (or its mission), tipped over or run out of
// time, and appends one CSV row (see kCsvHeader in scenario.hpp).
//
// Usage: scenario <file> [key=value...] [--csv results.csv] [--view]
//   <file>      key = value lines: seed, map (truth|sensors), speed, time_limit (simulated s),
//               driver (controller|rl), mission (a file, beside this one or from here)
//   key=value   overrides a line of the file
//   --csv       the file to append to (default scenarios.csv); a new one gets the header
//   --view      opens sim3d's 3D window (else no window at all)
// Exit status: 0 when the rover reached the end of its lap or did its mission, 1 otherwise, 2
// for a bad file or option, or a --csv of other columns. Each run has its own topics
// (ROBOT_NS=s<seed>_<pid>), so runs can go side by side.
#include <ihrs/core/log.hpp>
#include "link.hpp"
#include "mission.hpp"
#include "scenario.hpp"

#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

#ifndef DEMO_DIR
#error "DEMO_DIR must name the demo's folder"
#endif

namespace {

constexpr double kStartTimeout = 60; // real s for the simulator's first /clock

/// `ihrs launch` running the stack, with its output read on a thread: it counts restarts and
/// keeps the last lines, to show when the run fails.
class Stack {
public:
    Stack(const std::string& ihrs, const std::vector<std::string>& args) {
        int out[2];
        if (::pipe(out) != 0) {
            throw std::runtime_error("pipe failed");
        }
        pid_ = ::fork();
        if (pid_ < 0) {
            throw std::runtime_error("fork failed");
        }
        if (pid_ == 0) {
            ::setpgid(0, 0); // Ctrl+C reaches the scenario, which stops the stack once
            ::dup2(out[1], STDOUT_FILENO);
            ::dup2(out[1], STDERR_FILENO);
            ::close(out[0]);
            ::close(out[1]);
            std::vector<char*> argv{const_cast<char*>(ihrs.c_str()),
                                    const_cast<char*>("launch")};
            for (const std::string& a : args) {
                argv.push_back(const_cast<char*>(a.c_str()));
            }
            argv.push_back(nullptr);
            ::execvp(argv[0], argv.data());
            std::fprintf(stderr, "scenario: cannot run %s: %s\n", ihrs.c_str(),
                         std::strerror(errno));
            ::_exit(127);
        }
        ::close(out[1]);
        reader_ = std::thread([this, fd = out[0]] { read(fd); });
    }

    Stack(const Stack&) = delete;
    Stack& operator=(const Stack&) = delete;

    ~Stack() { stop(); }

    /// Whether `ihrs launch` has ended by itself (a required program gave up, or it could not
    /// start).
    bool exited() {
        if (status_) {
            return true;
        }
        int status = 0;
        if (::waitpid(pid_, &status, WNOHANG) == pid_) {
            status_ = status;
        }
        return status_.has_value();
    }

    /// Stops the stack (SIGINT: ihrs launch stops its programs, SIGKILL after 15 s) and waits.
    void stop() {
        if (!exited()) {
            ::kill(pid_, SIGINT);
            for (int k = 0; k < 150 && !exited(); ++k) {
                ::usleep(100'000);
            }
            if (!exited()) {
                ::kill(-pid_, SIGKILL);
                int status = 0;
                ::waitpid(pid_, &status, 0);
                status_ = status;
            }
        }
        if (reader_.joinable()) {
            reader_.join();
        }
    }

    int restarts() {
        std::lock_guard lock(mutex_);
        return restarts_;
    }

    std::string last_lines() {
        std::lock_guard lock(mutex_);
        std::string text;
        for (const std::string& line : last_) {
            text += line + "\n";
        }
        return text;
    }

private:
    void read(int fd) {
        FILE* in = ::fdopen(fd, "r");
        char buffer[4096];
        while (std::fgets(buffer, sizeof buffer, in) != nullptr) {
            std::string line = buffer;
            if (!line.empty() && line.back() == '\n') {
                line.pop_back();
            }
            std::lock_guard lock(mutex_);
            if (line.find(" restarting in ") != std::string::npos) {
                ++restarts_;
            }
            last_.push_back(line);
            if (last_.size() > 30) {
                last_.pop_front();
            }
        }
        std::fclose(in);
    }

    pid_t pid_ = -1;
    std::optional<int> status_;
    std::thread reader_;
    std::mutex mutex_;
    int restarts_ = 0;
    std::deque<std::string> last_;
};

/// Watches one run: the topics feed the statistics, and each update checks for the end.
class Watcher : public ihrs::core::Node {
public:
    Watcher(ihrs::core::NodeHandle node, const ScenarioSpec& spec, Stack& stack)
        : spec_(spec), stack_(stack), time_(node), speed_(node, "/sim_speed"),
          pose_(node, "/pose3d", [this](const Pose3d& p) { stats_.pose(p); }),
          goal_(node, "/goal", [this](const Goal& g) { stats_.goal(g); }),
          decision_(node, "/decision", [this](const Decision& d) { stats_.decision(d); }),
          mission_(node, "/mission_status", [this](const MissionStatus& m) { stats_.mission(m); }) {
        if (!spec.mission.empty()) {
            stats_.expect_mission();
        }
    }

    void on_update(double) override {
        if (done_) {
            return;
        }
        if (stack_.exited()) {
            finish("failed");
            return;
        }
        const double now = time_.now();
        if (now < 0) {
            if (++waiting_ > kStartTimeout * kHz) {
                ihrs::core::log::error("no /clock from sim3d in %g s", kStartTimeout);
                finish("failed");
            }
            return;
        }
        if (time_.speed() != spec_.speed && ++since_speed_ >= kHz) { // once a second at most
            speed_.publish(SimSpeed{spec_.speed});
            since_speed_ = 0;
        }
        last_time_ = now;
        // A stalled simulator must not hold the run forever: a real-time limit too.
        if (++ticks_ > (spec_.time_limit / spec_.speed * 3 + kStartTimeout) * kHz) {
            finish("timeout");
            return;
        }
        if (const auto result = stats_.result(now, spec_.time_limit)) {
            finish(*result);
        }
    }

    static constexpr double kHz = 20;

    [[nodiscard]] const std::optional<std::string>& result() const { return result_; }
    [[nodiscard]] double time() const { return std::max(0.0, last_time_); }
    [[nodiscard]] RunStats& stats() { return stats_; }

private:
    void finish(const std::string& result) {
        result_ = result;
        done_ = true;
        if (g_executor != nullptr) {
            g_executor->stop();
        }
    }

    ScenarioSpec spec_;
    Stack& stack_;
    SimTime time_;
    Output<SimSpeed> speed_;
    Input<Pose3d> pose_;
    Input<Goal> goal_;
    Input<Decision> decision_;
    Input<MissionStatus> mission_;
    RunStats stats_;
    std::optional<std::string> result_;
    bool done_ = false;
    double waiting_ = 0; // updates counted, as doubles: compared with seconds * kHz
    double ticks_ = 0;
    double since_speed_ = 1e6; // the first chance publishes
    double last_time_ = -1;
};

std::string ihrs_program() {
    if (const char* ihrs = std::getenv("IHRS"); ihrs != nullptr && *ihrs != '\0') {
        return ihrs;
    }
    const std::string bundled = std::string(DEMO_DIR) + "/.deps/install/bin/ihrs";
    return ::access(bundled.c_str(), X_OK) == 0 ? bundled : "ihrs";
}

/// The folder of this program: the other programs are built next to it.
std::string own_folder() {
    char path[4096];
    const ssize_t n = ::readlink("/proc/self/exe", path, sizeof path - 1);
    if (n <= 0) {
        return ".";
    }
    std::string p(path, static_cast<std::size_t>(n));
    return p.substr(0, p.rfind('/'));
}

void append_row(const std::string& csv, const std::string& row) {
    const bool fresh = [&] {
        std::ifstream in(csv);
        return !in || in.peek() == std::ifstream::traits_type::eof();
    }();
    std::ofstream out(csv, std::ios::app);
    if (fresh) {
        out << kCsvHeader << "\n";
    }
    out << row << "\n";
    if (!out) {
        throw std::runtime_error("cannot write " + csv);
    }
}

int usage() {
    std::fprintf(stderr, "usage: scenario <file> [key=value...] [--csv results.csv] [--view]\n");
    return 2;
}

} // namespace

int main(int argc, char** argv) {
    std::string file;
    std::string csv = "scenarios.csv";
    bool view = false;
    std::vector<std::string> overrides;
    for (int k = 1; k < argc; ++k) {
        const std::string arg = argv[k];
        if (arg == "--csv" && k + 1 < argc) {
            csv = argv[++k];
        } else if (arg == "--view") {
            view = true;
        } else if (arg.find('=') != std::string::npos && arg[0] != '-') {
            overrides.push_back(arg);
        } else if (file.empty() && arg[0] != '-') {
            file = arg;
        } else {
            return usage();
        }
    }
    if (file.empty()) {
        return usage();
    }
    ScenarioSpec spec;
    try {
        std::ifstream in(file);
        if (!in) {
            throw std::invalid_argument("cannot read " + file);
        }
        std::stringstream text;
        text << in.rdbuf();
        spec = parse_scenario(text.str(), overrides);
        if (!spec.mission.empty()) { // checked before anything starts
            namespace fs = std::filesystem;
            // Relative: beside the scenario file, else from the current folder.
            fs::path path = spec.mission;
            if (path.is_relative()) {
                const fs::path beside = fs::path(file).parent_path() / path;
                path = fs::absolute(fs::exists(beside) ? beside : path);
            }
            std::ifstream m(path);
            if (!m) {
                throw std::invalid_argument("mission: cannot read " + path.string());
            }
            std::stringstream mission_text;
            mission_text << m.rdbuf();
            std::string error;
            if (!parse_mission(mission_text.str(), path.string(), error)) {
                throw std::invalid_argument(error);
            }
            spec.mission = path.lexically_normal().string();
        }
    } catch (const std::invalid_argument& e) {
        std::fprintf(stderr, "scenario: %s\n", e.what());
        return 2;
    }

    { // a CSV of other columns (an older version's) is not mixed with this one's rows
        std::ifstream in(csv);
        std::string first;
        if (in && std::getline(in, first) && !header_matches(first)) {
            std::fprintf(stderr, "scenario: %s has other columns: use a new file\n", csv.c_str());
            return 2;
        }
    }

    // Before any topic: they take their segments from it.
    const std::string ns = "s" + std::to_string(spec.seed) + "_" + std::to_string(::getpid());
    ::setenv("ROBOT_NS", ns.c_str(), 1);
    if (!view) {
        ::setenv("SDL_VIDEODRIVER", "dummy", 1); // viewer3d still runs, without a window
    }
    const std::string folder = own_folder();
    std::vector<std::string> args{std::string(DEMO_DIR) + "/launch/rover3d.launch",
                                  "build=" + folder, "seed=" + std::to_string(spec.seed),
                                  "map=" + spec.map, "rocks=" + spec.map,
                                  "driver=" + driver_program(spec.driver)};
    if (view) {
        args.emplace_back("view=--view");
    }
    if (!spec.mission.empty()) {
        args.push_back("goals=mission " + spec.mission);
    }

    try {
        Stack stack(ihrs_program(), args);
        std::optional<std::string> result;
        double time = 0;
        std::string row;
        {
            ihrs::core::Context ctx;
            ihrs::core::Executor exec(ctx);
            Watcher watcher(ctx.create_node("scenario"), spec, stack);
            run(exec, watcher, Watcher::kHz); // until the end of the run, or Ctrl+C
            result = watcher.result();
            time = watcher.time();
            stack.stop();
            for (int k = stack.restarts(); k > 0; --k) {
                watcher.stats().restarted();
            }
            if (!result) {
                std::fprintf(stderr, "scenario: stopped before the end, no row written\n");
                return 1;
            }
            row = watcher.stats().csv_row(spec, *result, time);
        }
        if (*result == "failed") {
            std::fprintf(stderr, "scenario: the stack failed; its last lines:\n%s",
                         stack.last_lines().c_str());
        }
        append_row(csv, row);
        std::printf("%s\n%s\n", kCsvHeader, row.c_str());
        return *result == "reached" || *result == "done" ? 0 : 1;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "scenario: %s\n", e.what());
        return 1;
    }
}
