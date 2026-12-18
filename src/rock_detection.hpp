#pragma once

// Finding the loose rocks: from the simulator's truth, or from the lidar. Bumps in the height
// map say where rocks are; the raw lidar points on each rock then place it more finely than
// the map's 10 cm cells, and bare ground where it was makes the tracker forget it.

#include "messages.hpp"
#include "terrain_mapping.hpp"

#include <ihrs/algo/perception/bumps.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

/// A rock stands 3 cm above the ground around it, 0.2 to 0.4 m away; it is at most 30 cm
/// across. The smallest rock stands about 4.3 cm.
inline const perception::BumpParams kRockBumps{0.03, 0.4, 0.3, 6};

/// The rocks the simulator knows of, minus those collected in the bin.
inline Rocks rocks_from_truth(const Rocks& truth) {
    Rocks r;
    r.time = truth.time;
    for (int k = 0; k < std::clamp(truth.count, 0, kMaxRocks); ++k) {
        if (truth.rock[k].in_bin == 0) {
            r.rock[r.count++] = truth.rock[k];
        }
    }
    return r;
}

class RockTracker {
public:
    static constexpr double kMatch = 0.2;     // m: a bump this close is the same rock
    static constexpr int kForgetScans = 3;    // turns in a row of bare ground to forget one
    static constexpr double kRaised = 0.02;   // m above its ground: a point on the rock
    static constexpr double kBare = 0.015;    // m above its ground: a point on the ground
    static constexpr double kBareRadius = 0.04; // m around its centre where ground means gone

    /// Bumps in a height map: new rocks, or known ones seen again.
    void on_elevation(const Elevation& e) {
        const perception::ElevationMap map = to_map(e);
        for (const perception::Bump& b : perception::findBumps(map, kRockBumps)) {
            const double x = b.top.x();
            const double y = b.top.y();
            if (Tracked* t = nearest(x, y)) {
                t->size = b.size;
                continue;
            }
            const bool forgotten = std::any_of(gone_.begin(), gone_.end(), [&](const auto& g) {
                return std::hypot(g[0] - x, g[1] - y) < kMatch;
            });
            if (!forgotten) {
                const double ground = ring_median(map, x, y);
                tracked_.push_back({next_id_++, x, y, std::isnan(ground) ? b.top.z() : ground,
                                    b.top.z(), b.size});
            }
        }
    }

    /// One lidar turn: points on a rock place it; bare ground where it was forgets it.
    void on_points(const Points& p) {
        for (Tracked& t : tracked_) {
            const double radius = t.size / 2 + 0.03;
            double sx = 0;
            double sy = 0;
            int raised = 0;
            int bare = 0;
            for (int k = 0; k < kLidarPoints; ++k) {
                if (std::isnan(p.px[k]) ||
                    std::hypot(p.px[k] - p.x, p.py[k] - p.y) < kOwnLoadRange) {
                    continue; // a miss, or the rover's own load
                }
                const double d = std::hypot(p.px[k] - t.x, p.py[k] - t.y);
                const double above = p.pz[k] - t.ground;
                if (d < radius && above > kRaised && above < t.size + 0.05) {
                    sx += p.px[k];
                    sy += p.py[k];
                    ++raised;
                } else if (d < kBareRadius && above <= kBare) {
                    ++bare;
                }
            }
            if (raised > 0) {
                t.sum_x += sx;
                t.sum_y += sy;
                t.points += raised;
                t.x = t.sum_x / t.points;
                t.y = t.sum_y / t.points;
                t.bare_scans = 0;
            } else if (bare > 0) {
                ++t.bare_scans;
            }
        }
        for (const Tracked& t : tracked_) {
            if (t.bare_scans >= kForgetScans) {
                gone_.push_back({t.x, t.y});
            }
        }
        std::erase_if(tracked_, [](const Tracked& t) { return t.bare_scans >= kForgetScans; });
    }

    /// The rocks known now, by id; at most kMaxRocks.
    [[nodiscard]] Rocks rocks(double time) const {
        Rocks r;
        r.time = time;
        for (const Tracked& t : tracked_) { // in id order: ids only grow
            if (r.count == kMaxRocks) {
                break;
            }
            r.rock[r.count++] = {t.id, 0, static_cast<float>(t.x), static_cast<float>(t.y),
                                 static_cast<float>((t.ground + t.top) / 2),
                                 static_cast<float>(t.size)};
        }
        return r;
    }

private:
    struct Tracked {
        int id;
        double x, y;   // m, world
        double ground; // m, the ground around it
        double top;    // m, its highest cell
        double size;   // m across, from the height map
        double sum_x = 0, sum_y = 0;
        int points = 0;     // lidar points on it so far
        int bare_scans = 0; // turns in a row that saw bare ground at its centre
    };

    Tracked* nearest(double x, double y) {
        Tracked* best = nullptr;
        double best_d = kMatch;
        for (Tracked& t : tracked_) {
            const double d = std::hypot(t.x - x, t.y - y);
            if (d < best_d) {
                best_d = d;
                best = &t;
            }
        }
        return best;
    }

    static perception::ElevationMap to_map(const Elevation& e) {
        const int width = std::clamp(e.width, 1, kElevationCells);
        const int height = std::clamp(e.height, 1, kElevationCells);
        perception::ElevationMap map(width, height, e.resolution,
                                     ihrs::algo::Vector2(e.origin_x, e.origin_y));
        std::vector<double> h(static_cast<std::size_t>(width * height));
        for (std::size_t k = 0; k < h.size(); ++k) {
            h[k] = e.h[k];
        }
        map.setHeights(h);
        return map;
    }

    /// The median height of the known cells 0.2 to 0.4 m around (x, y); NaN if none.
    static double ring_median(const perception::ElevationMap& map, double x, double y) {
        std::vector<double> ring;
        const double res = map.getResolution();
        const int reach = static_cast<int>(std::ceil(kRockBumps.ring_radius / res));
        int ci = 0;
        int cj = 0;
        if (!map.cellOf(x, y, ci, cj)) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        for (int dj = -reach; dj <= reach; ++dj) {
            for (int di = -reach; di <= reach; ++di) {
                const double d = std::hypot(di, dj) * res;
                const int i = ci + di;
                const int j = cj + dj;
                if (d >= kRockBumps.ring_radius - 2 * res && d <= kRockBumps.ring_radius &&
                    i >= 0 && j >= 0 && i < map.getWidth() && j < map.getHeight() &&
                    map.isKnown(i, j)) {
                    ring.push_back(map.height(i, j));
                }
            }
        }
        if (ring.empty()) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        const auto mid = ring.begin() + static_cast<long>(ring.size() / 2);
        std::nth_element(ring.begin(), mid, ring.end());
        return *mid;
    }

    std::vector<Tracked> tracked_;
    std::vector<std::array<double, 2>> gone_; // where forgotten rocks were
    int next_id_ = 0;
};
