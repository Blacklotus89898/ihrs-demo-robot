#pragma once

// The room the robot drives in, and what the lidar sees of it.

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

struct Segment {
    double x1, y1, x2, y2;
};

struct Circle {
    double x, y, radius;
};

struct World {
    std::vector<Segment> walls;
    std::vector<Circle> pillars;
};

/// A box as four walls.
inline void add_box(World& w, double x1, double y1, double x2, double y2) {
    w.walls.push_back({x1, y1, x2, y1});
    w.walls.push_back({x2, y1, x2, y2});
    w.walls.push_back({x2, y2, x1, y2});
    w.walls.push_back({x1, y2, x1, y1});
}

/// A 3.6 m room around the 2 m square route, with obstacles off the route.
inline World demo_world() {
    World w;
    add_box(w, -0.8, -0.8, 2.8, 2.8); // the room
    add_box(w, 0.8, -0.6, 1.2, -0.4); // a crate just below the first leg
    add_box(w, -0.6, 1.2, -0.4, 1.8); // a cabinet left of the last leg
    w.pillars.push_back({1.0, 1.0, 0.35}); // inside the loop
    w.pillars.push_back({2.45, 1.0, 0.15});
    return w;
}

/// Distance along the ray from (x, y) at `angle` to the first obstacle, or `max_range`.
/// 0 if (x, y) is inside a pillar.
inline double cast_ray(const World& w, double x, double y, double angle, double max_range) {
    const double dx = std::cos(angle);
    const double dy = std::sin(angle);
    double best = max_range;
    for (const Segment& s : w.walls) {
        // Solve (x, y) + t (dx, dy) = (x1, y1) + u (x2 - x1, y2 - y1), t >= 0, u in [0, 1].
        const double ex = s.x2 - s.x1;
        const double ey = s.y2 - s.y1;
        const double denom = dx * ey - dy * ex;
        if (std::abs(denom) < 1e-12) {
            continue; // parallel
        }
        const double qx = s.x1 - x;
        const double qy = s.y1 - y;
        const double t = (qx * ey - qy * ex) / denom;
        const double u = (qx * dy - qy * dx) / denom;
        if (t >= 0 && u >= 0 && u <= 1) {
            best = std::min(best, t);
        }
    }
    for (const Circle& c : w.pillars) {
        const double px = x - c.x;
        const double py = y - c.y;
        const double b = px * dx + py * dy;
        const double cc = px * px + py * py - c.radius * c.radius;
        if (cc <= 0) {
            return 0; // inside
        }
        const double disc = b * b - cc;
        if (disc < 0 || b > 0) {
            continue; // misses, or points away
        }
        best = std::min(best, -b - std::sqrt(disc));
    }
    return best;
}
