#pragma once
// The road network: continuous ribbons joined end to end.
//
// Everything a vehicle can drive on is an Edge with a spine, whether it is a
// street, an arc of a roundabout or the path of a left turn through a junction.
// Position on it is (s, d): metres along the spine and metres to its right.
// Lanes are painted on the ribbon and priced by the lateral planner; nothing in
// the geometry or the collision code knows about them.
#include <string>
#include <vector>

#include "sim_core/math.hpp"
#include "sim_core/spatial_hash.hpp"

namespace sim {

struct Pose {
    Vec2 p;
    double z = 0, yaw = 0, pitch = 0;
};

// Position and direction only, without the trigonometry: for the inner loops.
struct Frame {
    Vec2 p, u;
    double z = 0, curvature = 0;
};

// Uniformly spaced samples; lookup is O(1).
class Spine {
public:
    struct Sample { Vec2 p; double yaw, z, curvature, pitch; Vec2 u; };

    // `dense` is any fine polyline with tangents; it is resampled by arc length.
    void build(const std::vector<Vec2>& dense, const std::vector<double>& yaw);
    // Applies a height profile z(s) after the plan shape is known.
    template <class F> void set_height(F&& z_of_s) {
        for (std::size_t i = 0; i < samples_.size(); ++i) samples_[i].z = z_of_s(i * ds_);
        for (std::size_t i = 0; i + 1 < samples_.size(); ++i) samples_[i].pitch = std::atan2(samples_[i + 1].z - samples_[i].z, ds_);
    }

    double length() const { return length_; }
    double curvature(double s) const { double t; const Sample* a = at(s, t); return lerp(a[0].curvature, a[1].curvature, t); }
    Pose eval(double s, double d) const {
        double t;
        const Sample* a = at(s, t);
        const double yaw = lerp_angle(a[0].yaw, a[1].yaw, t);
        const Vec2 u = heading(yaw);
        // Beyond either end the ribbon continues straight, so look-ahead and
        // the tail of a vehicle that has just entered are both well defined.
        const double over = s < 0 ? s : (s > length_ ? s - length_ : 0.0);
        const Vec2 base = a[0].p * (1 - t) + a[1].p * t + u * over;
        return {base + u.right() * d, lerp(a[0].z, a[1].z, t), yaw, a[0].pitch};
    }
    // As eval(), with the direction interpolated between samples 0.5 m apart.
    Frame frame(double s, double d) const {
        double t;
        const Sample* a = at(s, t);
        const Vec2 u = (a[0].u * (1 - t) + a[1].u * t).unit();
        const double over = s < 0 ? s : (s > length_ ? s - length_ : 0.0);
        return {a[0].p * (1 - t) + a[1].p * t + u * over + u.right() * d, u, lerp(a[0].z, a[1].z, t), lerp(a[0].curvature, a[1].curvature, t)};
    }
    // Nearest point: returns {s, d}. Exhaustive over samples, for tools and setup only.
    Vec2 project(Vec2 p) const;
    const std::vector<Sample>& samples() const { return samples_; }

private:
    const Sample* at(double s, double& t) const {
        const double k = std::clamp(s, 0.0, length_) / ds_;
        const std::size_t i = std::min(static_cast<std::size_t>(k), samples_.size() - 2);
        t = k - static_cast<double>(i);
        return &samples_[i];
    }
    std::vector<Sample> samples_;
    double length_ = 0, ds_ = 1;
};

enum class Turn : uint8_t { Straight, Left, Right, Merge, Exit };

struct Link {
    int to = -1;
    double offset = 0;  // d on the next edge = d here - offset
    Turn turn = Turn::Straight;
};

// Stretches of two junction paths whose swept areas overlap.
struct Conflict { int other; double s0, s1, o0, o1; };

struct LateralLimit { double s, lo, hi; };

// A street that somebody closes first runs empty; only then may its asphalt be
// used for something else.
enum class Flow : uint8_t { Open, Draining, Shut };

struct Edge {
    int id = -1;
    bool connector = false;
    Spine spine;
    double width = 3.5;
    int lanes = 1;
    double speed_limit = 13.9;
    std::vector<Link> links;           // empty: the network ends here
    std::vector<int> incoming;         // edges that link to this one
    std::vector<LateralLimit> limits;  // piecewise linear; empty means the full width
    std::vector<LateralLimit> built;   // the limits it was designed with

    // What the road is called and how important it is (7 motorway ... 1 living street)
    std::string name;
    double rank = 3;
    int twin = -1;        // the opposite carriageway of the same street
    bool ring = false;    // part of a roundabout
    int circle = -1;      // which one: streets of the ring, and the paths that lead along it
    double ring_from = 0; // a path that enters a ring: from here on it is on it
    double along_ring = 0; // a path that leaves a ring: up to here it runs beside those who stay on
    double mouth = 0;      // and so many metres of the street beyond are still in their way
    bool yields = false;  // gives way where there are no lights
    double pull = 1;      // for an exit: its share of the destinations

    // Changes made while traffic runs (surgery.cpp)
    Flow flow = Flow::Open;
    bool wanted = true;     // the player wants traffic on it
    int rev = -1;           // the same asphalt driven the other way
    bool reversed = false;  // this ribbon is the one that was added
    bool banned = false;    // connectors: a turn that has been forbidden
    bool works = false;     // some of its lanes are closed: `limits` has changed under the traffic
    double delay = 0;       // s a trip along it takes at the moment, 0 when free

    // Streets
    int end_junction = -1, start_junction = -1;
    double stop_line = 0;       // where cars stop, metres from the start
    double stop_line_bike = 0;  // motorbikes may wait further forward
    bool waiting_box = false;
    bool crossing = false;               // a zebra between the stop line and the junction
    std::vector<int> crosswalks, stops;  // indices into the network's lists

    // Connectors
    int junction = -1, from = -1, to = -1;
    Turn turn = Turn::Straight;
    int priority = 0;       // higher goes first
    int signal_group = -1;  // index into the junction's groups, -1 for none
    std::vector<Conflict> conflicts;
    double max_curvature = 0;
    bool tight = false;  // too tight for a bus or truck

    double length() const { return spine.length(); }
    double lane_width() const { return width / lanes; }
    double lane_center(int i) const { return -width / 2 + (i + 0.5) * lane_width(); }
    // Drivable interval of d at s. `bay` includes bus bays.
    void bounds(double s, double& lo, double& hi) const;
};

struct SignalPhase {
    std::vector<int> groups;  // groups that are green
    double green = 15.0;
};

enum class Light : uint8_t { Red, Yellow, Green };

struct Signal {
    int id = -1, junction = -1;
    int groups = 0;
    std::vector<SignalPhase> phases;
    double yellow = 3.0, all_red = 2.0;
    double time_scale = 1.0;
    bool on = true;  // false: switched off, the junction runs on priorities
    // running state
    int phase = 0;
    double t = 0;  // seconds into the current phase, including amber and all-red
    bool locked = false;
    int preempt_group = -1;
    double preempt_used = 0, preempt_rest = 0;  // s a siren has held this signal; s until one may again

    double phase_length(int p) const { return phases[p].green * time_scale + yellow + all_red; }
    Light light(int group) const;
    double remaining(int group) const;  // seconds until this group's colour changes
    bool group_in_phase(int group, int p) const;
};

struct Junction {
    int id = -1;
    Vec2 center;
    double radius = 0;
    std::vector<int> connectors, approaches, exits;
    int signal = -1;
    bool roundabout = false;
    int circle = -1;  // the ring it is on
    int group_count = 0;
};

// A roundabout as a whole.
struct Circle { double length = 0, area = 0; };  // m round, and m2 of asphalt

struct CrosswalkStop { int edge; double s; };
struct Crosswalk {
    int id = -1;
    std::vector<CrosswalkStop> stops;
    Vec2 a, b;              // kerb to kerb, for the walkers
    double width = 4.0;
    double period = 38, walk = 11, warn = 3;
    double t = 0;
    bool warning() const { return t >= period - walk - warn && t < period - walk; }
    bool walking() const { return t >= period - walk; }
};

struct BusStop { int id = -1, edge = -1; double s = 0, bay0 = 0, bay1 = 0, bay_width = 0, dwell = 7; };

// The smooth path from one pose to another that a junction path follows.
struct Curve {
    std::vector<Vec2> pts;
    std::vector<double> yaw;
    double min_radius() const;
};
Curve junction_curve(const Pose& a, const Pose& b);

class Network {
public:
    std::vector<Edge> edges;
    std::vector<Junction> junctions;
    std::vector<Circle> circles;
    std::vector<Signal> signals;
    std::vector<Crosswalk> crosswalks;
    std::vector<BusStop> bus_stops;

    int add_road(const std::vector<Vec2>& pts, const std::vector<double>& yaw, int lanes, double lane_w, double limit);
    int add_line(Vec2 a, Vec2 b, int lanes, double lane_w, double limit);
    int add_arc(Vec2 c, double r, double a0, double a1, int lanes, double lane_w, double limit);
    int add_junction(Vec2 center, double radius);
    // A path through a junction from lanes [l0,l1] of `from` to lanes starting at `m0` of `to`.
    int connect(int junction, int from, int l0, int l1, int to, int m0, Turn turn, int priority, int group);
    // The same along a given line, from the end of `from` to the start of `to`.
    int connect_along(int junction, int from, int l0, int l1, int to, int m0, const std::vector<Vec2>& pts, const std::vector<double>& yaw, Turn turn, int priority, int group);

    // Call once after building: conflict zones, incoming lists, routes, bounds.
    void finalize();
    // Call after changing crosswalks or bus_stops: tells each edge which are on it.
    void index_furniture();

    // Call after changing or adding edges: exits, routes and what each edge is fed by.
    void rewire();
    // Streets inside the network that somebody wants to go to, besides the exits.
    void set_targets(std::vector<int> streets);
    // Recomputes a few routes from the present delays, taking turns. Cheap enough for every tick.
    void refresh_routes(int rows);

    // Next link index on the way from `edge` to `target` (an exit, or a street given
    // to set_targets), or -1. Heavy vehicles have their own routes: they avoid turns
    // that are too tight for them.
    int next_link(int edge, int target, bool heavy = false) const {
        const int k = target < 0 ? -1 : target_index_[target];
        return k < 0 ? -1 : route_[(2 * static_cast<std::size_t>(k) + heavy) * edges.size() + edge];
    }
    // May a vehicle that is not on it yet be sent there?
    bool enterable(int edge) const {
        const Edge& e = edges[edge];
        return e.connector ? !e.banned && edges[e.to].flow == Flow::Open : e.flow == Flow::Open;
    }
    // Exits that traffic may use now.
    const std::vector<int>& sinks() const { return sinks_; }
    const Aabb& bounds() const { return bounds_; }
    // Nearest street (not connector) under a point; -1 when the point is off the road.
    int locate(Vec2 p, double& s, double& d, bool include_connectors = false) const;

    // Adds the ribbon that runs the other way on the asphalt of `edge`, with its
    // paths through the junctions at both ends. Returns its id; it starts shut.
    int add_reverse(int edge);
    // Whether traffic could get onto a street and off it again if it were open.
    bool usable(int edge) const {
        const Edge& e = edges[edge];
        return (e.start_junction < 0 || !e.incoming.empty()) && (e.end_junction < 0 || !e.links.empty());
    }
    // The streets (not connectors) from which no exit can be reached.
    std::vector<int> stranded() const;

private:
    void find_circles();
    void find_conflicts();
    void find_conflicts(int junction, int first);  // only pairs with a path numbered `first` or later
    void measure(Edge& e) const;
    void build_row(std::size_t row);
    std::vector<int> sinks_, wanted_targets_, targets_, target_index_, route_;
    std::size_t next_row_ = 0;
    std::vector<double> cost_;  // working buffer of build_row
    Aabb bounds_;
};

}  // namespace sim
