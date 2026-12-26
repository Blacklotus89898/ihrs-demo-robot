// Draws the map, the lidar's latest hits, the robot, its trail, the goals it was sent to,
// every planner's path (the chosen one bold) and, on the right, why it was chosen.
// Usage: viewer [picture.bmp]   saves the last frame when it ends
#include <ihrs/core/log.hpp>
#include "font.hpp"
#include "link.hpp"
#include "messages.hpp"
#include "world.hpp"

#include <SDL.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>

class Viewer : public ihrs::core::Node {
public:
    Viewer(ihrs::core::Executor& exec, ihrs::core::NodeHandle node, SDL_Renderer* renderer)
        : exec_(exec), renderer_(renderer),
          odom_(node, "/odom", [this](const Odom& o) { on_odom(o); }),
          goal_(node, "/goal", [this](const Goal& g) {
              goals_[g.waypoint] = {g.x, g.y};
              current_ = g.waypoint;
          }, ihrs::ipc::Start::Latest),
          map_in_(node, "/map", [this](const Map& m) { map_ = m; }, ihrs::ipc::Start::Latest),
          scan_in_(node, "/scan", [this](const Scan& s) { scan_ = s; }),
          clock_in_(node, "/clock", [this](const SimClock& c) {
              clock_ = c;
              last_clock_ = std::chrono::steady_clock::now();
          }, ihrs::ipc::Start::Latest),
          decision_in_(node, "/decision", [this](const Decision& d) { decision_ = d; },
                       ihrs::ipc::Start::Latest),
          paths_in_{{node, kPlannerTopics[kAStar], [this](const Path& p) { store(p); }},
                    {node, kPlannerTopics[kPrm], [this](const Path& p) { store(p); }},
                    {node, kPlannerTopics[kRrt], [this](const Path& p) { store(p); }},
                    {node, kPlannerTopics[kRrtStar], [this](const Path& p) { store(p); }}} {}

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

    void draw() const {
        color(18, 20, 26);
        SDL_RenderClear(renderer_);
        draw_map();
        color(38, 42, 52);
        for (int i = -4; i <= 8; ++i) { // a line every half metre
            line(i * 0.5, -2, i * 0.5, 4);
            line(-2, i * 0.5, 4, i * 0.5);
        }
        color(70, 76, 92); // the real room, to compare with the map
        for (const Segment& w : world_.walls) {
            line(w.x1, w.y1, w.x2, w.y2);
        }
        for (const Circle& c : world_.pillars) {
            for (int i = 0; i < 48; ++i) {
                const double a = i * 2 * std::numbers::pi / 48;
                const double b = (i + 1) * 2 * std::numbers::pi / 48;
                line(c.x + c.radius * std::cos(a), c.y + c.radius * std::sin(a),
                     c.x + c.radius * std::cos(b), c.y + c.radius * std::sin(b));
            }
        }
        color(235, 80, 80); // where the last scan hit something
        for (int i = 0; i < kBeams; ++i) {
            if (scan_.range[i] < kLidarRange) {
                const double a = scan_.theta + i * 2 * std::numbers::pi / kBeams;
                const double r = scan_.range[i];
                disc(scan_.x + r * std::cos(a), scan_.y + r * std::sin(a), 0.012);
            }
        }
        for (const auto& [index, p] : goals_) {
            index == current_ ? color(255, 190, 60) : color(90, 98, 115);
            disc(p.first, p.second, 0.07);
        }
        draw_paths();
        color(60, 130, 220);
        for (std::size_t i = 1; i < trail_.size(); ++i) {
            line(trail_[i - 1].first, trail_[i - 1].second, trail_[i].first, trail_[i].second);
        }
        // Grey when the simulator is silent (paused is not silent: it still sends /clock).
        const bool live = std::chrono::steady_clock::now() - last_clock_ < std::chrono::milliseconds(300);
        live ? color(90, 220, 140) : color(120, 120, 120);
        disc(robot_.x, robot_.y, 0.15);
        color(18, 20, 26);
        for (double side = -0.012; side <= 0.012; side += 0.004) { // heading, drawn thick
            const double ox = -std::sin(robot_.theta) * side;
            const double oy = std::cos(robot_.theta) * side;
            line(robot_.x + ox, robot_.y + oy, robot_.x + ox + 0.14 * std::cos(robot_.theta),
                 robot_.y + oy + 0.14 * std::sin(robot_.theta));
        }
        draw_panel();
    }

    static constexpr int kView = 600;  // pixels: the 4 x 4 m room
    static constexpr int kPanel = 330; // pixels: the decision, right of the room

private:
    static constexpr double kScale = 150; // pixels per metre
    static constexpr Uint8 kColors[kPlanners][3] = {
        {255, 150, 50}, {180, 120, 255}, {60, 210, 230}, {255, 95, 170}};

    void store(const Path& p) {
        if (p.planner >= 0 && p.planner < kPlanners) {
            paths_[p.planner] = p;
        }
    }

    /// The paths to the current goal: the others thin and dim, the chosen one bold on top.
    void draw_paths() const {
        for (int i = 0; i < kPlanners; ++i) {
            if (i != decision_.winner && paths_[i].waypoint == decision_.waypoint) {
                const Uint8* c = kColors[i];
                color(static_cast<Uint8>(c[0] * 2 / 3), static_cast<Uint8>(c[1] * 2 / 3),
                      static_cast<Uint8>(c[2] * 2 / 3));
                polyline(paths_[i], 0.0F);
            }
        }
        const int w = decision_.winner;
        if (w >= 0 && w < kPlanners && paths_[w].waypoint == decision_.waypoint) {
            color(kColors[w][0], kColors[w][1], kColors[w][2]);
            for (float offset = -2; offset <= 2; offset += 1) {
                polyline(paths_[w], offset);
            }
        }
    }

    void polyline(const Path& p, float offset) const {
        for (int k = 1; k < p.count; ++k) {
            SDL_RenderDrawLineF(renderer_, px(p.x[k - 1]) + offset, py(p.y[k - 1]),
                                px(p.x[k]) + offset, py(p.y[k]));
            SDL_RenderDrawLineF(renderer_, px(p.x[k - 1]), py(p.y[k - 1]) + offset, px(p.x[k]),
                                py(p.y[k]) + offset);
        }
    }

    /// Each planner's score, the choice, and how the score is made.
    void draw_panel() const {
        const SDL_Rect panel{kView, 0, kPanel, kView};
        color(26, 28, 36);
        SDL_RenderFillRect(renderer_, &panel);
        const int x = kView + 14;
        color(230, 232, 240);
        text(x, 16, "DECISION", 3);
        char buf[64];
        const int w = decision_.winner;
        std::snprintf(buf, sizeof buf, "WAYPOINT %d", decision_.waypoint);
        color(150, 156, 175);
        text(x, 52, buf);
        // The simulated time, top right: paused in red, faster or slower in yellow.
        std::snprintf(buf, sizeof buf, clock_.speed == 0 ? "PAUSED" : "X%g", clock_.speed);
        clock_.speed == 0 ? color(235, 80, 80) : clock_.speed == 1 ? color(110, 116, 135)
                                                                  : color(255, 190, 60);
        text(kView + kPanel - 14 - 12 * static_cast<int>(std::strlen(buf)), 22, buf);
        std::snprintf(buf, sizeof buf, "%.1f S", clock_.time);
        color(110, 116, 135);
        text(kView + kPanel - 14 - 12 * static_cast<int>(std::strlen(buf)), 52, buf);
        if (w >= 0 && w < kPlanners) {
            color(kColors[w][0], kColors[w][1], kColors[w][2]);
            std::snprintf(buf, sizeof buf, "FOLLOWING %s", kPlannerNames[w]);
        } else {
            color(235, 80, 80);
            std::snprintf(buf, sizeof buf, "NO PATH: STRAIGHT ON");
        }
        text(x, 74, buf);

        color(150, 156, 175);
        text(x + 14, 112, "PLAN COST  LEN  CLR   MS");
        for (int i = 0; i < kPlanners; ++i) {
            const int y = 136 + i * 26;
            if (i == w) {
                const SDL_Rect row{kView + 6, y - 5, kPanel - 12, 24};
                color(52, 56, 70);
                SDL_RenderFillRect(renderer_, &row);
            }
            const SDL_Rect swatch{x, y, 8, 14};
            color(kColors[i][0], kColors[i][1], kColors[i][2]);
            SDL_RenderFillRect(renderer_, &swatch);
            if (decision_.has_path[i] != 0) {
                std::snprintf(buf, sizeof buf, "%-4s%5.2f%5.2f%5.2f%5.1f", kPlannerNames[i],
                              static_cast<double>(decision_.cost[i]),
                              static_cast<double>(decision_.length[i]),
                              static_cast<double>(decision_.clearance[i]),
                              static_cast<double>(decision_.compute_ms[i]));
            } else {
                std::snprintf(buf, sizeof buf, "%-4s  NO PATH", kPlannerNames[i]);
            }
            i == w ? color(240, 242, 250) : color(170, 176, 195);
            text(x + 14, y, buf);
        }

        color(110, 116, 135);
        int y = 260;
        for (const char* line :
             {"LOWEST COST WINS:", "COST = LENGTH (M)", "  + 0.15 X TURNS (RAD)", "  + 6 X (0.25 - CLR)",
              "  + 2 X PLANNING (S)", "SWITCHES ONLY IF 10%", "AND 0.15 CHEAPER.", "",
              "CLR: ROBOT EDGE TO", "NEAREST WALL (M)"}) {
            text(x, y, line);
            y += 22;
        }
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

    /// Free cells dark, occupied ones light, unknown ones not drawn.
    void draw_map() const {
        for (int j = 0; j < map_.height; ++j) {
            for (int i = 0; i < map_.width; ++i) {
                const std::uint8_t p = map_.cell[j * map_.width + i];
                if (p == kUnknown) {
                    continue;
                }
                const auto shade = static_cast<Uint8>(26 + p * 2);
                color(shade, shade, static_cast<Uint8>(shade + 8));
                const double x = map_.origin_x + i * map_.resolution;
                const double y = map_.origin_y + (j + 1) * map_.resolution;
                const SDL_FRect cell{px(x), py(y), static_cast<float>(map_.resolution * kScale),
                                     static_cast<float>(map_.resolution * kScale)};
                SDL_RenderFillRectF(renderer_, &cell);
            }
        }
    }
    static constexpr std::size_t kTrail = 4000;

    void on_odom(const Odom& o) {
        if (o.time < robot_.time) {
            trail_.clear(); // the simulator restarted
        }
        robot_ = o;
        trail_.emplace_back(o.x, o.y);
        if (trail_.size() > kTrail) {
            trail_.pop_front();
        }
    }

    void color(Uint8 r, Uint8 g, Uint8 b) const { SDL_SetRenderDrawColor(renderer_, r, g, b, 255); }
    static float px(double x) { return static_cast<float>((x + 1) * kScale); }
    static float py(double y) { return static_cast<float>((3 - y) * kScale); }
    void line(double x1, double y1, double x2, double y2) const {
        SDL_RenderDrawLineF(renderer_, px(x1), py(y1), px(x2), py(y2));
    }
    void disc(double x, double y, double radius) const {
        for (double dy = -radius; dy <= radius; dy += 0.5 / kScale) {
            const double half = std::sqrt(radius * radius - dy * dy);
            line(x - half, y + dy, x + half, y + dy);
        }
    }

    ihrs::core::Executor& exec_;
    SDL_Renderer* renderer_;
    Odom robot_;
    std::deque<std::pair<double, double>> trail_;
    std::map<int, std::pair<double, double>> goals_;
    int current_ = -1;
    World world_ = demo_world();
    Map map_{};
    Scan scan_{};
    Input<Odom> odom_;
    Input<Goal> goal_;
    Input<Map> map_in_;
    Input<Scan> scan_in_;
    SimClock clock_{};
    std::chrono::steady_clock::time_point last_clock_;
    Input<SimClock> clock_in_;
    Decision decision_{};
    Path paths_[kPlanners]{};
    Input<Decision> decision_in_;
    Input<Path> paths_in_[kPlanners];
};

int main(int argc, char** argv) {
    constexpr int kWidth = Viewer::kView + Viewer::kPanel;
    constexpr int kHeight = Viewer::kView;
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        ihrs::core::log::error("SDL: %s", SDL_GetError());
        return 1;
    }
    SDL_Window* window = SDL_CreateWindow("ihrs demo robot", SDL_WINDOWPOS_CENTERED,
                                          SDL_WINDOWPOS_CENTERED, kWidth, kHeight, 0);
    SDL_Renderer* renderer = window ? SDL_CreateRenderer(window, -1, 0) : nullptr;
    if (renderer == nullptr) {
        ihrs::core::log::error("SDL: %s", SDL_GetError());
        return 1;
    }
    {
        ihrs::core::Context ctx;
        ihrs::core::Executor exec(ctx);
        Viewer viewer(exec, ctx.create_node("viewer"), renderer);
        run(exec, viewer, 60);
        if (argc > 1) {
            viewer.draw();
            SDL_Surface* picture =
                SDL_CreateRGBSurfaceWithFormat(0, kWidth, kHeight, 32, SDL_PIXELFORMAT_ARGB8888);
            SDL_RenderReadPixels(renderer, nullptr, SDL_PIXELFORMAT_ARGB8888, picture->pixels,
                                 picture->pitch);
            SDL_SaveBMP(picture, argv[1]);
            SDL_FreeSurface(picture);
        }
    }
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
}
