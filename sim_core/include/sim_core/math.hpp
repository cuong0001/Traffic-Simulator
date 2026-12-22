#pragma once
// Vectors, oriented boxes and the Separating Axis Theorem. Header-only: these
// run in the innermost loops and must inline.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace sim {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 1.0 / 60.0;  // the one and only physics step

struct Vec2 {
    double x = 0.0, y = 0.0;
    Vec2 operator+(Vec2 o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(Vec2 o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(double k) const { return {x * k, y * k}; }
    double dot(Vec2 o) const { return x * o.x + y * o.y; }
    double cross(Vec2 o) const { return x * o.y - y * o.x; }
    double norm() const { return std::sqrt(x * x + y * y); }  // metres: no need for hypot's care
    Vec2 unit() const { const double n = norm(); return n > 1e-12 ? Vec2{x / n, y / n} : Vec2{1, 0}; }
    // The side a right-hand-traffic kerb is on when facing along this vector.
    Vec2 right() const { return {y, -x}; }
};

inline Vec2 heading(double yaw) { return {std::cos(yaw), std::sin(yaw)}; }
inline double wrap_angle(double a) {
    while (a > kPi) a -= 2 * kPi;
    while (a < -kPi) a += 2 * kPi;
    return a;
}
inline double lerp(double a, double b, double t) { return a + (b - a) * t; }
inline double lerp_angle(double a, double b, double t) { return a + wrap_angle(b - a) * t; }

// An oriented box standing on the ground plane. `u` is the unit heading.
struct Obb {
    Vec2 c;
    Vec2 u{1, 0};
    double hl = 0.5, hw = 0.5;  // half length, half width
    double z = 0.0;             // height of the base, so a bridge clears the road below

    double radius() const { return std::sqrt(hl * hl + hw * hw); }
    std::array<Vec2, 4> corners() const {
        const Vec2 r = u.right();
        return {c + u * hl + r * hw, c + u * hl - r * hw, c - u * hl - r * hw, c - u * hl + r * hw};
    }
    Obb inflated(double m) const { Obb o = *this; o.hl += m; o.hw += m; return o; }
};

struct SatResult {
    bool overlap = false;
    double depth = 0.0;  // penetration along `normal`
    Vec2 normal;         // minimum translation direction: moves A out of B
};

constexpr double kLevelClearance = 3.5;  // bodies further apart in height never touch

// Exact box against box. Two rectangles overlap unless one of their four edge
// normals separates them; the axis with the least overlap is the MTV.
inline SatResult obb_sat(const Obb& a, const Obb& b) {
    SatResult r;
    if (std::abs(a.z - b.z) > kLevelClearance) return r;
    const Vec2 d = b.c - a.c;
    const Vec2 ar = a.u.right(), br = b.u.right();
    const double c = std::abs(a.u.dot(b.u)), s = std::abs(a.u.dot(br));
    double best = 1e18;
    Vec2 axis;
    const auto test = [&](Vec2 ax, double ra, double rb) {
        const double dist = d.dot(ax);
        const double pen = ra + rb - std::abs(dist);
        if (pen <= 0.0) return false;
        if (pen < best) { best = pen; axis = dist > 0 ? ax * -1.0 : ax; }
        return true;
    };
    if (!test(a.u, a.hl, b.hl * c + b.hw * s)) return r;
    if (!test(ar, a.hw, b.hl * s + b.hw * c)) return r;
    if (!test(b.u, a.hl * c + a.hw * s, b.hl)) return r;
    if (!test(br, a.hl * s + a.hw * c, b.hw)) return r;
    r.overlap = true;
    r.depth = best;
    r.normal = axis;
    return r;
}

// PCG32. The standard library's distributions differ between compilers, which
// would make a seed mean different traffic on different machines.
class Rng {
public:
    explicit Rng(uint64_t seed = 1) { state_ = seed * 6364136223846793005ULL + 1442695040888963407ULL; next(); }
    uint32_t next() {
        const uint64_t old = state_;
        state_ = old * 6364136223846793005ULL + 1442695040888963407ULL;
        const uint32_t x = static_cast<uint32_t>(((old >> 18u) ^ old) >> 27u);
        const uint32_t rot = static_cast<uint32_t>(old >> 59u);
        return (x >> rot) | (x << ((32 - rot) & 31));
    }
    double uniform() { return next() / 4294967296.0; }
    double range(double a, double b) { return a + (b - a) * uniform(); }

private:
    uint64_t state_;
};

}  // namespace sim
