#pragma once

// Finding the loose rocks: from the simulator's truth, or from the lidar. Bumps in the height
// map say where rocks are; the raw lidar points on each rock then place it more finely than
// the map's 10 cm cells, and rays passing where it was make the tracker forget it.

#include "messages.hpp"
#include "terrain_mapping.hpp"

#include <ihrs/algo/perception/bumps.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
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

/// Rocks from the lidar. The height map averages each 10 cm cell, so a small rock soon fades
/// into the ground around it; the map serves as the ground level instead (the median of the
/// cells 0.2 to 0.4 m around each cell). A raw point standing 3 cm above that level, within 4 m,
/// or a bump in the map, makes a candidate. The raw points around a candidate, within 4 m of the
/// lidar, then decide. A plane is fitted to the ground 0.16 to 0.4 m around it (slopes, and
/// ground seen from one side, are fine). A rock has 2 points or more standing 2 cm above that
/// plane near its centre, one of them 3 cm (the smallest rock stands 4.3 cm; a plane fitted to
/// few points can be 2 cm off), less than 16 cm apart. Not judged, as no rock: ground steeper
/// than 27 degrees (the arm collects from gentle ground; a ridge's curve fools the plane), and a
/// boulder's edge (more than 2 raised points in the ground ring, or a map cell 12 cm above the
/// level within 0.3 m). Confirming a rock gives it the next id and places it at the mean of the
/// points on it (afresh when a turn's points are 6 cm off it: seeing one side leans by 3 cm at
/// most). A candidate judged 3 times without that is dropped. Rays passing through a
/// rock's place in 3 turns, with no sighting between, forget it, and its place is then
/// ignored: the height map never lowers a cell, so the rock's mark stays there.
/// Watches /collector for the rock it has just put in the bin: its count rises as it goes idle
/// (target -1 by then), so the target is the last one seen while busy. A count going down is a
/// restarted collector, not a rock.
class CollectedWatch {
public:
    std::optional<int> update(const CollectorState& s) {
        const bool rose = count_ >= 0 && s.collected > count_;
        if (s.collected < count_) {
            target_ = -1; // a new collector: what the old one was after says nothing
        }
        count_ = s.collected;
        const int taken = target_;
        if (s.target >= 0) {
            target_ = s.target;
        }
        return rose && taken >= 0 ? std::optional<int>(taken) : std::nullopt;
    }

private:
    int count_ = -1;  // none seen yet
    int target_ = -1; // the last rock it was after
};

class RockTracker {
public:
    static constexpr double kMatch = 0.2;       // m: a seed this close is the same rock
    static constexpr double kSeedRise = 0.03;   // m above the ground level: a seed point
    static constexpr double kSeedRange = 4.0;   // m from the lidar, horizontally
    static constexpr int kMaxSeeds = 20;        // new candidates per turn, at most
    static constexpr int kForgetScans = 3;      // turns of rays through it, unseen between
    static constexpr int kMaxLooks = 3;         // judged turns for a candidate to confirm
    static constexpr double kInner = 0.14;      // m: points this close may be on the rock
    static constexpr double kGroundFrom = 0.16; // m: the ground ring, from here...
    static constexpr double kGroundTo = 0.40;   // m: ...to here
    static constexpr int kMinGround = 12;       // ground points needed to judge
    static constexpr double kRaised = 0.02;     // m above the ground plane: a point on the rock
    static constexpr int kMinRaised = 2;        // raised points in one turn to see a rock
    static constexpr double kMinTop = 0.03;     // m: and the highest at least this high
    static constexpr double kMoved = 0.06;      // m: a turn's points this far off: it moved
    static constexpr double kMaxSize = 0.16;    // m: raised points wider apart are no rock
    static constexpr double kMaxSlope = 0.5;    // ground steeper than this (27 deg) is not judged
    static constexpr int kMaxOuterRaised = 2;   // raised points in the ground ring: no more
    static constexpr double kBigRise = 0.12;    // m: a map cell this high nearby is a boulder
    static constexpr double kBigReach = 0.3;    // m: ...this near
    static constexpr int kMinThrough = 2;       // rays through its place in a turn: it is gone

    /// A height map: the ground level for seeds, and its bumps as candidates.
    void on_elevation(const Elevation& e) {
        map_ = std::make_unique<perception::ElevationMap>(to_map(e));
        level_.assign(map_->getHeights().size(), std::numeric_limits<double>::quiet_NaN());
        for (int j = 0; j < map_->getHeight(); ++j) {
            for (int i = 0; i < map_->getWidth(); ++i) {
                level_[static_cast<std::size_t>(j * map_->getWidth() + i)] = ring_median(i, j);
            }
        }
        for (const perception::Bump& b : perception::findBumps(*map_, kRockBumps)) {
            add_candidate(b.top.x(), b.top.y());
        }
    }

    /// One lidar turn: seeds candidates, then confirms, places and forgets rocks.
    void on_points(const Points& p) {
        seed(p);
        for (Tracked& t : tracked_) {
            look_at(t, p);
        }
        for (const Tracked& t : tracked_) {
            if (t.id >= 0 && t.bare_scans >= kForgetScans) {
                gone_.push_back({t.x, t.y});
            }
        }
        std::erase_if(tracked_, [](const Tracked& t) {
            return t.id >= 0 ? t.bare_scans >= kForgetScans : t.looks >= kMaxLooks;
        });
    }

    /// Forgets a confirmed rock now, and ignores its place from then on: the collector took it
    /// (rays cannot show its place bare from beside it, within kOwnLoadRange). An unknown id
    /// does nothing.
    void forget(int id) {
        for (const Tracked& t : tracked_) {
            if (t.id == id) {
                gone_.push_back({t.x, t.y});
            }
        }
        std::erase_if(tracked_, [id](const Tracked& t) { return t.id == id; });
    }

    /// The rocks confirmed and not forgotten, by id; at most kMaxRocks.
    [[nodiscard]] Rocks rocks(double time) const {
        std::vector<const Tracked*> confirmed;
        for (const Tracked& t : tracked_) {
            if (t.id >= 0) {
                confirmed.push_back(&t);
            }
        }
        std::sort(confirmed.begin(), confirmed.end(),
                  [](const Tracked* a, const Tracked* b) { return a->id < b->id; });
        Rocks r;
        r.time = time;
        for (const Tracked* t : confirmed) {
            if (r.count == kMaxRocks) {
                break;
            }
            r.rock[r.count++] = {t->id, 0, static_cast<float>(t->x), static_cast<float>(t->y),
                                 static_cast<float>(t->ground + t->height / 2),
                                 static_cast<float>(t->size)};
        }
        return r;
    }

private:
    struct Tracked {
        int id;            // -1 until confirmed
        double x, y;       // m, world
        double ground = 0; // m, the ground plane at (x, y)
        double size = 0;   // m across, from the points on it
        double height = 0; // m above the ground, from the points on it
        double sum_x = 0, sum_y = 0;
        int points = 0;     // raised points on it so far
        int bare_scans = 0; // turns with rays through its place since it was last seen
        int looks = 0;      // judged turns while a candidate
    };

    struct Near {
        double dx, dy, z, d;
    };

    void add_candidate(double x, double y) {
        const auto close = [&](double ox, double oy) {
            return std::hypot(ox - x, oy - y) < kMatch;
        };
        if (std::none_of(tracked_.begin(), tracked_.end(),
                         [&](const Tracked& t) { return close(t.x, t.y); }) &&
            std::none_of(gone_.begin(), gone_.end(),
                         [&](const auto& g) { return close(g[0], g[1]); })) {
            tracked_.push_back({-1, x, y});
        }
    }

    /// Points standing above the ground level make candidates.
    void seed(const Points& p) {
        if (!map_) {
            return;
        }
        int seeds = 0;
        for (int k = 0; k < kLidarPoints && seeds < kMaxSeeds; ++k) {
            const double range = std::hypot(p.px[k] - p.x, p.py[k] - p.y);
            int i = 0;
            int j = 0;
            if (std::isnan(p.px[k]) || range < kOwnLoadRange || range > kSeedRange ||
                !map_->cellOf(p.px[k], p.py[k], i, j)) {
                continue;
            }
            const double level = level_[static_cast<std::size_t>(j * map_->getWidth() + i)];
            const double above = p.pz[k] - level;
            if (above > kSeedRise && above < 0.3) {
                const std::size_t before = tracked_.size();
                add_candidate(p.px[k], p.py[k]);
                seeds += tracked_.size() > before ? 1 : 0;
            }
        }
    }

    void look_at(Tracked& t, const Points& p) {
        if (std::hypot(t.x - p.x, t.y - p.y) > kSeedRange) {
            return; // too far: too few points, too far apart
        }
        near_.clear();
        for (int k = 0; k < kLidarPoints; ++k) {
            if (std::isnan(p.px[k]) || std::hypot(p.px[k] - p.x, p.py[k] - p.y) < kOwnLoadRange) {
                continue; // a miss, or the rover's own load
            }
            const double dx = p.px[k] - t.x;
            const double dy = p.py[k] - t.y;
            const double d = std::hypot(dx, dy);
            if (d < kGroundTo) {
                near_.push_back({dx, dy, p.pz[k], d});
            }
        }
        double plane[3];
        if (!fit_ground(plane)) {
            return; // too little ground seen to judge
        }
        if (std::hypot(plane[1], plane[2]) > kMaxSlope || beside_big(t.x, t.y)) {
            t.looks += t.id < 0 ? 1 : 0;
            return;
        }
        const auto above = [&](const Near& n) {
            return n.z - (plane[0] + plane[1] * n.dx + plane[2] * n.dy);
        };
        const auto on_rock = [&](const Near& n) {
            return n.d < kInner && above(n) > kRaised && above(n) < 0.3;
        };
        double sx = 0;
        double sy = 0;
        double top = 0;
        int raised = 0;
        int outer = 0;
        for (const Near& n : near_) {
            if (on_rock(n)) {
                sx += t.x + n.dx;
                sy += t.y + n.dy;
                top = std::max(top, above(n));
                ++raised;
            } else if (n.d >= kGroundFrom && above(n) > kRaised) {
                ++outer; // part of something bigger, unless only a stray point or two
            }
        }
        if (outer > kMaxOuterRaised) { // a boulder's edge
            t.looks += t.id < 0 ? 1 : 0;
            return;
        }
        double spread = 0;
        if (raised > 0) {
            const double mx = sx / raised;
            const double my = sy / raised;
            for (const Near& n : near_) {
                if (on_rock(n)) {
                    spread = std::max(spread, std::hypot(t.x + n.dx - mx, t.y + n.dy - my));
                }
            }
        }
        if (raised >= kMinRaised && top >= kMinTop && 2 * spread <= kMaxSize) {
            const double mx = sx / raised;
            const double my = sy / raised;
            t.ground = plane[0] + plane[1] * (mx - t.x) + plane[2] * (my - t.y);
            if (std::hypot(mx - t.x, my - t.y) > kMoved) { // nudged: start its place afresh
                t.sum_x = 0;
                t.sum_y = 0;
                t.points = 0;
            }
            t.sum_x += sx;
            t.sum_y += sy;
            t.points += raised;
            t.x = t.sum_x / t.points;
            t.y = t.sum_y / t.points;
            t.size = std::clamp(std::max(t.size, 2 * spread), 0.04, kMaxSize);
            t.height = std::max(t.height, top);
            t.bare_scans = 0;
            if (t.id < 0) {
                t.id = next_id_++;
            }
            return;
        }
        if (t.id < 0) {
            ++t.looks;
        }
        if (raised == 0 && t.id >= 0 && rays_through(t, p) >= kMinThrough) {
            ++t.bare_scans;
        }
    }

    /// Whether a map cell within kBigReach of (x, y) stands kBigRise above its ground level: a
    /// boulder, which the map does keep (a sample rock stays under 5 cm in it).
    [[nodiscard]] bool beside_big(double x, double y) const {
        if (!map_) {
            return false;
        }
        int ci = 0;
        int cj = 0;
        if (!map_->cellOf(x, y, ci, cj)) {
            return false;
        }
        const double res = map_->getResolution();
        const int reach = static_cast<int>(std::ceil(kBigReach / res));
        const int j_end = std::min(cj + reach, map_->getHeight() - 1);
        const int i_end = std::min(ci + reach, map_->getWidth() - 1);
        for (int j = std::max(cj - reach, 0); j <= j_end; ++j) {
            for (int i = std::max(ci - reach, 0); i <= i_end; ++i) {
                const double level = level_[static_cast<std::size_t>(j * map_->getWidth() + i)];
                if (std::hypot(i - ci, j - cj) * res <= kBigReach && map_->isKnown(i, j) &&
                    map_->height(i, j) - level > kBigRise) {
                    return true;
                }
            }
        }
        return false;
    }

    /// Rays of a turn that pass within its radius of rock t's centre, low enough to hit it:
    /// each says the rock is not there. Its place leans towards the lidar that saw it (the
    /// mean of the points on its near side), by less than its radius, so such a ray would have
    /// met its near face.
    [[nodiscard]] int rays_through(const Tracked& t, const Points& p) const {
        const double core = t.size / 2;
        int through = 0;
        for (int k = 0; k < kLidarPoints; ++k) {
            const double vx = p.px[k] - p.x;
            const double vy = p.py[k] - p.y;
            const double length2 = vx * vx + vy * vy;
            if (std::isnan(p.px[k]) || length2 < kOwnLoadRange * kOwnLoadRange) {
                continue;
            }
            const double s = ((t.x - p.x) * vx + (t.y - p.y) * vy) / length2; // 0 lidar, 1 hit
            if (s <= 0 || s > 1) {
                continue; // it stops short of the rock's centre
            }
            const double z = p.z + s * (p.pz[k] - p.z);
            if (std::hypot(p.x + s * vx - t.x, p.y + s * vy - t.y) < core &&
                z > t.ground - 0.02 && z < t.ground + 0.6 * t.height) {
                ++through;
            }
        }
        return through;
    }

    /// Fits z = a + b dx + c dy to the ground ring in near_, twice, the second time without
    /// points more than 2 cm off the first fit. False if the ring holds too few points.
    bool fit_ground(double (&plane)[3]) const {
        bool have = false;
        for (int round = 0; round < 2; ++round) {
            double m[3][4] = {};
            int used = 0;
            for (const Near& n : near_) {
                if (n.d < kGroundFrom) {
                    continue;
                }
                if (have &&
                    std::abs(n.z - (plane[0] + plane[1] * n.dx + plane[2] * n.dy)) > kRaised) {
                    continue;
                }
                const double row[3] = {1, n.dx, n.dy};
                for (int a = 0; a < 3; ++a) {
                    for (int b = 0; b < 3; ++b) {
                        m[a][b] += row[a] * row[b];
                    }
                    m[a][3] += row[a] * n.z;
                }
                ++used;
            }
            if (used < kMinGround || !solve3(m, plane)) {
                return false;
            }
            have = true;
        }
        return true;
    }

    /// Solves a 3 x 3 system (augmented); false if it is near singular (ground seen on a line).
    static bool solve3(double (&m)[3][4], double (&out)[3]) {
        for (int c = 0; c < 3; ++c) {
            int pivot = c;
            for (int r = c + 1; r < 3; ++r) {
                if (std::abs(m[r][c]) > std::abs(m[pivot][c])) {
                    pivot = r;
                }
            }
            if (std::abs(m[pivot][c]) < 1e-9) {
                return false;
            }
            std::swap(m[c], m[pivot]);
            for (int r = 0; r < 3; ++r) {
                if (r != c) {
                    const double f = m[r][c] / m[c][c];
                    for (int k = c; k < 4; ++k) {
                        m[r][k] -= f * m[c][k];
                    }
                }
            }
        }
        for (int c = 0; c < 3; ++c) {
            out[c] = m[c][3] / m[c][c];
        }
        return true;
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

    /// The median height of the known cells 0.2 to 0.4 m around cell (ci, cj); NaN if fewer
    /// than kRockBumps.min_ring_cells.
    [[nodiscard]] double ring_median(int ci, int cj) const {
        const double res = map_->getResolution();
        const int reach = static_cast<int>(std::ceil(kRockBumps.ring_radius / res));
        ring_.clear();
        for (int dj = -reach; dj <= reach; ++dj) {
            for (int di = -reach; di <= reach; ++di) {
                const double d = std::hypot(di, dj) * res;
                const int i = ci + di;
                const int j = cj + dj;
                if (d >= kRockBumps.ring_radius - 2 * res && d <= kRockBumps.ring_radius &&
                    i >= 0 && j >= 0 && i < map_->getWidth() && j < map_->getHeight() &&
                    map_->isKnown(i, j)) {
                    ring_.push_back(map_->height(i, j));
                }
            }
        }
        if (static_cast<int>(ring_.size()) < kRockBumps.min_ring_cells) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        const auto mid = ring_.begin() + static_cast<long>(ring_.size() / 2);
        std::nth_element(ring_.begin(), mid, ring_.end());
        return *mid;
    }

    std::unique_ptr<perception::ElevationMap> map_; // the last height map
    std::vector<double> level_;                     // its ground level, per cell
    mutable std::vector<double> ring_;              // scratch for ring_median
    std::vector<Tracked> tracked_;            // candidates and rocks
    std::vector<std::array<double, 2>> gone_; // where forgotten rocks and candidates were
    std::vector<Near> near_;                  // scratch for look_at
    int next_id_ = 0;
};
