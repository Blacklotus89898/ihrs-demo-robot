// Draws the map, the lidar's latest hits, the robot, its trail and the goals it was sent to.
// Usage: viewer [picture.bmp]   saves the last frame when it ends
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
          scan_in_(node, "/scan", [this](const Scan& s) { scan_ = s; }) {}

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
        color(60, 130, 220);
        for (std::size_t i = 1; i < trail_.size(); ++i) {
            line(trail_[i - 1].first, trail_[i - 1].second, trail_[i].first, trail_[i].second);
        }
        // Grey when the simulator is silent.
        const bool live = std::chrono::steady_clock::now() - last_odom_ < std::chrono::milliseconds(300);
        live ? color(90, 220, 140) : color(120, 120, 120);
        disc(robot_.x, robot_.y, 0.15);
        color(18, 20, 26);
        for (double side = -0.012; side <= 0.012; side += 0.004) { // heading, drawn thick
            const double ox = -std::sin(robot_.theta) * side;
            const double oy = std::cos(robot_.theta) * side;
            line(robot_.x + ox, robot_.y + oy, robot_.x + ox + 0.14 * std::cos(robot_.theta),
                 robot_.y + oy + 0.14 * std::sin(robot_.theta));
        }
    }

private:
    static constexpr double kScale = 150; // pixels per metre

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
        last_odom_ = std::chrono::steady_clock::now();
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
    std::chrono::steady_clock::time_point last_odom_;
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
};

int main(int argc, char** argv) {
    constexpr int kSize = 600; // 4 x 4 metres
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        std::cerr << "SDL: " << SDL_GetError() << "\n";
        return 1;
    }
    SDL_Window* window = SDL_CreateWindow("ihrs demo robot", SDL_WINDOWPOS_CENTERED,
                                          SDL_WINDOWPOS_CENTERED, kSize, kSize, 0);
    SDL_Renderer* renderer = window ? SDL_CreateRenderer(window, -1, 0) : nullptr;
    if (renderer == nullptr) {
        std::cerr << "SDL: " << SDL_GetError() << "\n";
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
                SDL_CreateRGBSurfaceWithFormat(0, kSize, kSize, 32, SDL_PIXELFORMAT_ARGB8888);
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
