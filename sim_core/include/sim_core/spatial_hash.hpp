#pragma once
// Uniform grid over the world, rebuilt every tick in O(N) by counting sort.
// A body is registered in every cell its bounding box touches, so a query only
// has to visit the cells its own box touches; a stamp removes duplicates.
#include <cstdint>
#include <vector>

#include "sim_core/math.hpp"

namespace sim {

struct Aabb {
    double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
    void add(Vec2 p, double m = 0.0) {
        x0 = std::min(x0, p.x - m); y0 = std::min(y0, p.y - m);
        x1 = std::max(x1, p.x + m); y1 = std::max(y1, p.y + m);
    }
    static Aabb of(const Obb& o) {
        const Vec2 r = o.u.right();
        const double ex = std::abs(o.u.x) * o.hl + std::abs(r.x) * o.hw;
        const double ey = std::abs(o.u.y) * o.hl + std::abs(r.y) * o.hw;
        return {o.c.x - ex, o.c.y - ey, o.c.x + ex, o.c.y + ey};
    }
};

class SpatialHash {
public:
    static constexpr double kCell = 16.5;  // 1.5 x the longest vehicle

    void set_bounds(const Aabb& world) {
        ox_ = world.x0 - kCell; oy_ = world.y0 - kCell;
        nx_ = std::max(1, static_cast<int>((world.x1 - ox_) / kCell) + 2);
        ny_ = std::max(1, static_cast<int>((world.y1 - oy_) / kCell) + 2);
        start_.assign(static_cast<std::size_t>(nx_) * ny_ + 1, 0);
    }

    void rebuild(const std::vector<Aabb>& boxes) {
        std::fill(start_.begin(), start_.end(), 0);
        for (const Aabb& b : boxes) for_cells(b, [&](int c) { ++start_[c + 1]; });
        for (std::size_t i = 1; i < start_.size(); ++i) start_[i] += start_[i - 1];
        items_.resize(start_.back());
        fill_.assign(start_.begin(), start_.end() - 1);
        for (uint32_t i = 0; i < boxes.size(); ++i)
            for_cells(boxes[i], [&](int c) { items_[fill_[c]++] = i; });
        if (stamp_.size() < boxes.size()) stamp_.resize(boxes.size(), 0);
    }

    // Calls f(index) once for each body whose cells touch `area`.
    template <class F>
    void query(const Aabb& area, F&& f) {
        if (++tick_ == 0) { std::fill(stamp_.begin(), stamp_.end(), 0); tick_ = 1; }
        for_cells(area, [&](int c) {
            for (uint32_t k = start_[c]; k < start_[c + 1]; ++k) {
                const uint32_t i = items_[k];
                if (stamp_[i] == tick_) continue;
                stamp_[i] = tick_;
                f(i);
            }
        });
    }

    // Lower-left corners of occupied cells, for the debug overlay.
    std::vector<Vec2> occupied_cells() const {
        std::vector<Vec2> out;
        for (int y = 0; y < ny_; ++y)
            for (int x = 0; x < nx_; ++x)
                if (start_[y * nx_ + x + 1] > start_[y * nx_ + x])
                    out.push_back({ox_ + x * kCell, oy_ + y * kCell});
        return out;
    }

private:
    template <class F>
    void for_cells(const Aabb& b, F&& f) const {
        const auto cl = [](double v, int n) { return std::clamp(static_cast<int>(std::floor(v / kCell)), 0, n - 1); };
        const int x0 = cl(b.x0 - ox_, nx_), x1 = cl(b.x1 - ox_, nx_);
        const int y0 = cl(b.y0 - oy_, ny_), y1 = cl(b.y1 - oy_, ny_);
        for (int y = y0; y <= y1; ++y)
            for (int x = x0; x <= x1; ++x) f(y * nx_ + x);
    }

    double ox_ = 0, oy_ = 0;
    int nx_ = 1, ny_ = 1;
    std::vector<uint32_t> start_{0, 0}, fill_, items_, stamp_;
    uint32_t tick_ = 0;
};

}  // namespace sim
