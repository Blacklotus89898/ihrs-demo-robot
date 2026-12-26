// Shows the rover on the hills from above, twice: on the real terrain (left) and on the
// terrain its lidar has seen so far (right). Both are shaded by height, with steep cells
// hatched red and unseen ones grey, and carry every planner's path (the chosen one bold),
// the rover and its trail, and the loose rocks: the real ones (left, hollow once in the bin)
// and those found (right, the collector's target ringed). Below: the arbiter's decision, with
// what each path climbs, and what the collector is doing.
// Usage: viewer3d [--map truth|sensors] [picture.bmp]
//   --map: the terrain the planners use, marked above its pane (default sensors)
//   picture.bmp: saves the last frame when it ends
#include <ihrs/core/log.hpp>
#include "collector.hpp"
#include "font.hpp"
#include "link.hpp"
#include "messages.hpp"
#include "terrain_colors.hpp"
#include "terrain_mapping.hpp"

#include <SDL.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

class Viewer3d : public ihrs::core::Node {
public:
    static constexpr int kPane = 480;               // pixels: 16 x 16 m
    static constexpr int kGap = 10;                 // pixels between the panes
    static constexpr int kTitle = 30;               // pixels above the panes
    static constexpr int kPanel = 256;              // pixels below them
    static constexpr int kWidth = 2 * kPane + kGap; // the window
    static constexpr int kHeight = kTitle + kPane + kPanel;

    Viewer3d(ihrs::core::Executor& exec, ihrs::core::NodeHandle node, SDL_Renderer* renderer,
             bool planning_on_truth)
        : exec_(exec), renderer_(renderer), on_truth_(planning_on_truth),
          odom_(node, "/odom", [this](const Odom& o) { on_odom(o); }),
          pose_(node, "/pose3d", [this](const Pose3d& p) { tilt_ = p; }),
          goal_(node, "/goal", [this](const Goal& g) {
              goals_[g.waypoint] = {g.x, g.y};
              current_ = g.waypoint;
          }, ihrs::ipc::Start::Latest),
          truth_in_(node, "/elevation_true", [this](const Elevation& e) { panes_[0].take(e); },
                    ihrs::ipc::Start::Latest),
          seen_in_(node, "/elevation", [this](const Elevation& e) { panes_[1].take(e); },
                   ihrs::ipc::Start::Latest),
          clock_in_(node, "/clock", [this](const SimClock& c) {
              clock_ = c;
              last_clock_ = std::chrono::steady_clock::now();
          }, ihrs::ipc::Start::Latest),
          decision_in_(node, "/decision", [this](const Decision& d) { decision_ = d; },
                       ihrs::ipc::Start::Latest),
          rocks_true_in_(node, "/rocks_true", [this](const Rocks& r) { on_true_rocks(r); },
                         ihrs::ipc::Start::Latest),
          rocks_in_(node, "/rocks", [this](const Rocks& r) { *found_ = r; },
                    ihrs::ipc::Start::Latest),
          collector_in_(node, "/collector", [this](const CollectorState& c) { collector_ = c; },
                        ihrs::ipc::Start::Latest),
          paths_in_{{node, kPlannerTopics[kAStar], [this](const Path& p) { store(p); }},
                    {node, kPlannerTopics[kPrm], [this](const Path& p) { store(p); }},
                    {node, kPlannerTopics[kRrt], [this](const Path& p) { store(p); }},
                    {node, kPlannerTopics[kRrtStar], [this](const Path& p) { store(p); }}} {
        for (Pane& pane : panes_) {
            pane.texture = SDL_CreateTexture(renderer_, SDL_PIXELFORMAT_ARGB8888,
                                             SDL_TEXTUREACCESS_STREAMING, kElevationCells,
                                             kElevationCells);
        }
    }
    ~Viewer3d() override {
        for (Pane& pane : panes_) {
            SDL_DestroyTexture(pane.texture);
        }
    }
    Viewer3d(const Viewer3d&) = delete;
    Viewer3d& operator=(const Viewer3d&) = delete;

    void on_update(double) override {
        SDL_Event event;
        while (SDL_PollEvent(&event) != 0) {
            if (event.type == SDL_QUIT) {
                exec_.stop();
            }
        }
        draw();
        SDL_RenderPresent(renderer_);
    }

    void draw() {
        color(18, 20, 26);
        SDL_RenderClear(renderer_);
        for (int p = 0; p < 2; ++p) {
            draw_pane(p);
        }
        draw_panel();
    }

private:
    static constexpr double kScale = kPane / 16.0; // pixels per metre
    static constexpr Uint8 kColors[kPlanners][3] = {
        {255, 150, 50}, {180, 120, 255}, {60, 210, 230}, {255, 95, 170}};

    /// One terrain: the newest heights, turned into a picture when the pane is next drawn
    /// (a few ms, so not for every message).
    struct Pane {
        SDL_Texture* texture = nullptr;
        std::unique_ptr<Elevation> heights = std::make_unique<Elevation>();
        bool fresh = false; // new heights since the picture was made
        bool any = false;   // heights have come at all
        void take(const Elevation& e) {
            *heights = e;
            fresh = any = true;
        }
    };

    void draw_pane(int p) {
        Pane& pane = panes_[p];
        const int left = p * (kPane + kGap);
        if (pane.fresh) {
            pane.fresh = false;
            const auto terrain = std::make_unique<TerrainMap>(to_terrain(*pane.heights));
            terrain_pixels(*terrain, pixels_);
            SDL_UpdateTexture(pane.texture, nullptr, pixels_.data(),
                              kElevationCells * static_cast<int>(sizeof(std::uint32_t)));
        }
        const SDL_Rect area{left, kTitle, kPane, kPane};
        if (pane.any) {
            SDL_RenderCopy(renderer_, pane.texture, nullptr, &area);
        } else {
            color(42, 44, 52);
            SDL_RenderFillRect(renderer_, &area);
            color(150, 156, 175);
            text(left + 120, kTitle + kPane / 2,
                 p == 0 ? "NO /ELEVATION_TRUE" : "NO /ELEVATION YET");
        }
        color(230, 232, 240);
        text(left + 6, 8, p == 0 ? "REAL TERRAIN" : "WHAT THE LIDAR SAW");
        if ((p == 0) == on_truth_) {
            color(255, 190, 60);
            text(left + kPane - 6 - 12 * 17, 8, "PLANNERS USE THIS");
        }

        for (const auto& [index, g] : goals_) {
            index == current_ ? color(255, 190, 60) : color(200, 204, 215);
            disc(left, g.first, g.second, 0.18);
        }
        draw_rocks(p, left);
        draw_paths(left);
        color(60, 130, 220);
        for (std::size_t i = 1; i < trail_.size(); ++i) {
            line(left, trail_[i - 1].first, trail_[i - 1].second, trail_[i].first,
                 trail_[i].second);
        }
        const bool live =
            std::chrono::steady_clock::now() - last_clock_ < std::chrono::milliseconds(300);
        live ? color(90, 220, 140) : color(120, 120, 120);
        disc(left, robot_.x, robot_.y, 0.4); // the rover's size to the planners
        color(18, 20, 26);
        for (double side = -0.04; side <= 0.04; side += 0.02) {
            const double ox = -std::sin(robot_.theta) * side;
            const double oy = std::cos(robot_.theta) * side;
            line(left, robot_.x + ox, robot_.y + oy, robot_.x + ox + 0.4 * std::cos(robot_.theta),
                 robot_.y + oy + 0.4 * std::sin(robot_.theta));
        }
    }

    /// Keeps each rock's last place on the ground, where it is shown once in the bin.
    void on_true_rocks(const Rocks& r) {
        *truth_rocks_ = r;
        for (int k = 0; k < std::clamp(r.count, 0, kMaxRocks); ++k) {
            if (r.rock[k].in_bin == 0) {
                ground_[r.rock[k].id] = {r.rock[k].x, r.rock[k].y};
            }
        }
    }

    /// Left the real rocks (a ring where one was picked up), right those found, with the
    /// collector's target ringed in orange while it works: the lidar numbers rocks its own way.
    void draw_rocks(int p, int left) const {
        const Rocks& rocks = p == 0 ? *truth_rocks_ : *found_;
        const bool busy = collector_ && collector_->state != static_cast<int>(Step::Idle);
        for (int k = 0; k < std::clamp(rocks.count, 0, kMaxRocks); ++k) {
            const RockInfo& r = rocks.rock[k];
            const double radius = std::max(static_cast<double>(r.size) / 2, 0.15);
            if (r.in_bin != 0) {
                const auto at = ground_.find(r.id);
                if (at != ground_.end()) {
                    color(150, 156, 175);
                    ring(left, at->second.first, at->second.second, radius);
                }
                continue;
            }
            p == 0 ? color(215, 218, 228) : color(225, 195, 120);
            disc(left, r.x, r.y, radius);
            if (p == 1 && busy && r.id == collector_->target) { // its ids are /rocks's
                color(255, 190, 60);
                ring(left, r.x, r.y, 0.3);
            }
        }
    }

    void store(const Path& p) {
        if (p.planner >= 0 && p.planner < kPlanners) {
            paths_[p.planner] = p;
        }
    }

    /// The paths to the current goal: the others thin and dim, the chosen one bold on top.
    void draw_paths(int left) const {
        for (int i = 0; i < kPlanners; ++i) {
            if (i != decision_.winner && paths_[i].waypoint == decision_.waypoint) {
                const Uint8* c = kColors[i];
                color(static_cast<Uint8>(c[0] * 2 / 3), static_cast<Uint8>(c[1] * 2 / 3),
                      static_cast<Uint8>(c[2] * 2 / 3));
                polyline(left, paths_[i], 0.0F);
            }
        }
        const int w = decision_.winner;
        if (w >= 0 && w < kPlanners && paths_[w].waypoint == decision_.waypoint) {
            color(kColors[w][0], kColors[w][1], kColors[w][2]);
            for (float offset = -1; offset <= 1; offset += 1) {
                polyline(left, paths_[w], offset);
            }
        }
    }

    void polyline(int left, const Path& p, float offset) const {
        for (int k = 1; k < p.count; ++k) {
            SDL_RenderDrawLineF(renderer_, px(left, p.x[k - 1]) + offset, py(p.y[k - 1]),
                                px(left, p.x[k]) + offset, py(p.y[k]));
            SDL_RenderDrawLineF(renderer_, px(left, p.x[k - 1]), py(p.y[k - 1]) + offset,
                                px(left, p.x[k]), py(p.y[k]) + offset);
        }
    }

    /// Each planner's score with what its path climbs, the choice, the tilt and the cost.
    void draw_panel() const {
        const int top = kTitle + kPane;
        const SDL_Rect panel{0, top, kWidth, kPanel};
        color(26, 28, 36);
        SDL_RenderFillRect(renderer_, &panel);
        const int x = 14;
        char buf[80];
        const int w = decision_.winner;
        color(230, 232, 240);
        text(x, top + 12, "DECISION", 3);
        if (decision_.waypoint >= kDetourWaypoint) {
            std::snprintf(buf, sizeof buf, "DETOUR");
        } else {
            std::snprintf(buf, sizeof buf, "WAYPOINT %d", decision_.waypoint);
        }
        color(150, 156, 175);
        text(x + 170, top + 18, buf);
        if (w >= 0 && w < kPlanners) {
            color(kColors[w][0], kColors[w][1], kColors[w][2]);
            std::snprintf(buf, sizeof buf, "FOLLOWING %s", kPlannerNames[w]);
        } else {
            color(235, 80, 80);
            std::snprintf(buf, sizeof buf, "NO PATH: WAITING");
        }
        text(x + 300, top + 18, buf);

        color(150, 156, 175);
        text(x + 14, top + 52, "PLAN COST  LEN  CLR CLIMB STP   MS");
        for (int i = 0; i < kPlanners; ++i) {
            const int y = top + 76 + i * 26;
            if (i == w) {
                const SDL_Rect row{6, y - 5, 448, 24};
                color(52, 56, 70);
                SDL_RenderFillRect(renderer_, &row);
            }
            const SDL_Rect swatch{x, y, 8, 14};
            color(kColors[i][0], kColors[i][1], kColors[i][2]);
            SDL_RenderFillRect(renderer_, &swatch);
            if (decision_.has_path[i] != 0) {
                std::snprintf(buf, sizeof buf, "%-4s%5.1f%5.1f%5.2f%6.2f%4.0f%5.0f",
                              kPlannerNames[i], static_cast<double>(decision_.cost[i]),
                              static_cast<double>(decision_.length[i]),
                              static_cast<double>(decision_.clearance[i]),
                              static_cast<double>(decision_.climb[i]),
                              decision_.steepest[i] * 180 / std::numbers::pi,
                              static_cast<double>(decision_.compute_ms[i]));
            } else {
                std::snprintf(buf, sizeof buf, "%-4s  NO PATH", kPlannerNames[i]);
            }
            i == w ? color(240, 242, 250) : color(170, 176, 195);
            text(x + 14, y, buf);
        }
        color(110, 116, 135);
        text(x, top + 190, "CLIMB: M UP  STP: DEG  CLR: M");

        // Right half: time, tilt, and how the cost is made.
        const int rx = kPane + kGap + 14;
        std::snprintf(buf, sizeof buf, clock_.speed == 0 ? "PAUSED" : "X%g", clock_.speed);
        clock_.speed == 0 ? color(235, 80, 80)
        : clock_.speed == 1 ? color(110, 116, 135)
                            : color(255, 190, 60);
        text(rx, top + 18, buf);
        std::snprintf(buf, sizeof buf, "%.1f S", clock_.time);
        color(110, 116, 135);
        text(rx + 100, top + 18, buf);
        const double tilt = std::max(std::abs(tilt_.roll), std::abs(tilt_.pitch)) * 180 /
                            std::numbers::pi;
        tilt >= 30 ? color(235, 80, 80) : tilt > 10 ? color(255, 190, 60) : color(150, 156, 175);
        std::snprintf(buf, sizeof buf, "ROLL %3.0f PITCH %3.0f",
                      tilt_.roll * 180 / std::numbers::pi, tilt_.pitch * 180 / std::numbers::pi);
        text(rx + 220, top + 18, buf);

        color(110, 116, 135);
        int y = top + 52;
        for (const char* line : {"LOWEST COST WINS:", "COST = LENGTH + 0.15 X TURNS",
                                 "  + 6 X (0.25 - CLR) + 2 X PLAN S", "  + 3 X CLIMB",
                                 "  + 4 X (STEEPEST - 15 DEG, RAD)",
                                 "SLOWS FROM 10 DEG, STOPS AT 30."}) {
            text(rx, y, line);
            y += 22;
        }
        // The legend for the panes.
        const auto swatch = [&](int sx, std::uint32_t c, const char* label) {
            const SDL_Rect r{sx, top + 190, 14, 14};
            color(static_cast<Uint8>(c >> 16), static_cast<Uint8>(c >> 8), static_cast<Uint8>(c));
            SDL_RenderFillRect(renderer_, &r);
            color(150, 156, 175);
            text(sx + 20, top + 190, label);
        };
        swatch(rx, cell_pixel(0, 0, 0, 0), "LOW");
        swatch(rx + 80, cell_pixel(1.5F, 0, 0, 0), "HIGH");
        swatch(rx + 170, cell_pixel(0, kCellBlocked, 0, 0), "TOO STEEP");
        swatch(rx + 320, kUnknownPixel, "UNSEEN");

        // What the collector is doing.
        const bool busy = collector_ && collector_->state != static_cast<int>(Step::Idle);
        busy ? color(255, 190, 60) : color(150, 156, 175);
        text(x, top + 222, collector_line(collector_).c_str());
    }

    /// Text at a pixel position, in `scale`-sized pixels.
    void text(int x, int y, const char* s, int scale = 2) const {
        for (; *s != '\0'; ++s, x += 6 * scale) {
            const Glyph* g = glyph_of(*s);
            if (g == nullptr) {
                continue;
            }
            for (int r = 0; r < 7; ++r) {
                for (int c = 0; c < 5; ++c) {
                    if ((g->rows[r] >> (4 - c) & 1) != 0) {
                        const SDL_Rect dot{x + c * scale, y + r * scale, scale, scale};
                        SDL_RenderFillRect(renderer_, &dot);
                    }
                }
            }
        }
    }

    static constexpr std::size_t kTrail = 4000;

    void on_odom(const Odom& o) {
        if (o.time < robot_.time) {
            trail_.clear(); // the simulator restarted
        }
        robot_ = o;
        if (trail_.empty() ||
            std::hypot(o.x - trail_.back().first, o.y - trail_.back().second) > 0.02) {
            trail_.emplace_back(o.x, o.y);
        }
        if (trail_.size() > kTrail) {
            trail_.pop_front();
        }
    }

    void color(Uint8 r, Uint8 g, Uint8 b) const {
        SDL_SetRenderDrawColor(renderer_, r, g, b, 255);
    }
    static float px(int left, double x) { return static_cast<float>(left + (x + 8) * kScale); }
    static float py(double y) { return static_cast<float>(kTitle + (8 - y) * kScale); }
    void line(int left, double x1, double y1, double x2, double y2) const {
        SDL_RenderDrawLineF(renderer_, px(left, x1), py(y1), px(left, x2), py(y2));
    }
    void disc(int left, double x, double y, double radius) const {
        for (double dy = -radius; dy <= radius; dy += 0.5 / kScale) {
            const double half = std::sqrt(radius * radius - dy * dy);
            line(left, x - half, y + dy, x + half, y + dy);
        }
    }
    void ring(int left, double x, double y, double radius) const {
        constexpr int kSides = 24;
        for (int k = 0; k < kSides; ++k) {
            const double a = 2 * std::numbers::pi * k / kSides;
            const double b = 2 * std::numbers::pi * (k + 1) / kSides;
            line(left, x + radius * std::cos(a), y + radius * std::sin(a),
                 x + radius * std::cos(b), y + radius * std::sin(b));
        }
    }

    ihrs::core::Executor& exec_;
    SDL_Renderer* renderer_;
    bool on_truth_;
    Pane panes_[2];
    std::vector<std::uint32_t> pixels_;
    Odom robot_;
    Pose3d tilt_{};
    std::deque<std::pair<double, double>> trail_;
    std::map<int, std::pair<double, double>> goals_;
    int current_ = -1;
    SimClock clock_{};
    std::chrono::steady_clock::time_point last_clock_;
    Decision decision_{};
    Path paths_[kPlanners]{};
    std::unique_ptr<Rocks> truth_rocks_ = std::make_unique<Rocks>(); // 2 kB each
    std::unique_ptr<Rocks> found_ = std::make_unique<Rocks>();
    std::map<int, std::pair<double, double>> ground_; // each real rock's last place on the ground
    std::optional<CollectorState> collector_;
    Input<Odom> odom_;
    Input<Pose3d> pose_;
    Input<Goal> goal_;
    Input<Elevation> truth_in_;
    Input<Elevation> seen_in_;
    Input<SimClock> clock_in_;
    Input<Decision> decision_in_;
    Input<Rocks> rocks_true_in_;
    Input<Rocks> rocks_in_;
    Input<CollectorState> collector_in_;
    Input<Path> paths_in_[kPlanners];
};

int main(int argc, char** argv) {
    bool on_truth = false;
    const char* picture = nullptr;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--map") == 0 && i + 1 < argc &&
            (std::strcmp(argv[i + 1], "truth") == 0 || std::strcmp(argv[i + 1], "sensors") == 0)) {
            on_truth = std::strcmp(argv[++i], "truth") == 0;
        } else if (argv[i][0] != '-' && picture == nullptr) {
            picture = argv[i];
        } else {
            std::cerr << "usage: viewer3d [--map truth|sensors] [picture.bmp]\n";
            return 2;
        }
    }
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        ihrs::core::log::error("SDL: %s", SDL_GetError());
        return 1;
    }
    SDL_Window* window =
        SDL_CreateWindow("ihrs demo rover", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                         Viewer3d::kWidth, Viewer3d::kHeight, 0);
    SDL_Renderer* renderer = window ? SDL_CreateRenderer(window, -1, 0) : nullptr;
    if (renderer == nullptr) {
        ihrs::core::log::error("SDL: %s", SDL_GetError());
        return 1;
    }
    {
        ihrs::core::Context ctx;
        ihrs::core::Executor exec(ctx);
        // 300 kB of heights and paths: on the heap, and destroyed before ctx.
        const auto viewer =
            std::make_unique<Viewer3d>(exec, ctx.create_node("viewer3d"), renderer, on_truth);
        run(exec, *viewer, 30);
        if (picture != nullptr) {
            viewer->draw();
            SDL_Surface* shot = SDL_CreateRGBSurfaceWithFormat(0, Viewer3d::kWidth,
                                                               Viewer3d::kHeight, 32,
                                                               SDL_PIXELFORMAT_ARGB8888);
            SDL_RenderReadPixels(renderer, nullptr, SDL_PIXELFORMAT_ARGB8888, shot->pixels,
                                 shot->pitch);
            SDL_SaveBMP(shot, picture);
            SDL_FreeSurface(shot);
        }
    }
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
}
