#include "sim_core/network.hpp"

#include "sim_core/wiring.hpp"

#include <limits>
#include <queue>

namespace sim {

// ---------------------------------------------------------------- Spine ----

void Spine::build(const std::vector<Vec2>& dense, const std::vector<double>& yaw) {
    std::vector<double> acc(dense.size(), 0.0);
    for (std::size_t i = 1; i < dense.size(); ++i) acc[i] = acc[i - 1] + (dense[i] - dense[i - 1]).norm();
    length_ = acc.back();
    const int n = std::max(2, static_cast<int>(std::ceil(length_ / 0.5)) + 1);
    ds_ = length_ / (n - 1);
    samples_.resize(n);
    std::size_t j = 0;
    for (int i = 0; i < n; ++i) {
        const double s = std::min(i * ds_, length_);
        while (j + 2 < dense.size() && acc[j + 1] < s) ++j;
        const double span = std::max(1e-9, acc[j + 1] - acc[j]);
        const double t = std::clamp((s - acc[j]) / span, 0.0, 1.0);
        samples_[i] = {dense[j] * (1 - t) + dense[j + 1] * t, lerp_angle(yaw[j], yaw[j + 1], t), 0.0, 0.0, 0.0, {}};
        samples_[i].u = heading(samples_[i].yaw);
    }
    for (int i = 0; i < n; ++i) {
        const int a = std::max(0, i - 1), b = std::min(n - 1, i + 1);
        samples_[i].curvature = wrap_angle(samples_[b].yaw - samples_[a].yaw) / ((b - a) * ds_);
    }
}

Vec2 Spine::project(Vec2 p) const {
    double best = 1e18;
    std::size_t bi = 0;
    for (std::size_t i = 0; i < samples_.size(); ++i) {
        const Vec2 e = p - samples_[i].p;
        const double q = e.dot(e);
        if (q < best) { best = q; bi = i; }
    }
    double s = bi * ds_;
    for (int k = 0; k < 3; ++k) {
        const Pose q = eval(s, 0);
        s = std::clamp(s + (p - q.p).dot(heading(q.yaw)), 0.0, length_);
    }
    const Pose q = eval(s, 0);
    return {s, (p - q.p).dot(heading(q.yaw).right())};
}

// ----------------------------------------------------------------- Edge ----

void Edge::bounds(double s, double& lo, double& hi) const {
    lo = -width / 2;
    hi = width / 2;
    if (limits.empty()) return;
    if (s <= limits.front().s) { lo = limits.front().lo; hi = limits.front().hi; return; }
    for (std::size_t i = 1; i < limits.size(); ++i) {
        if (s > limits[i].s) continue;
        const double t = (s - limits[i - 1].s) / std::max(1e-9, limits[i].s - limits[i - 1].s);
        lo = lerp(limits[i - 1].lo, limits[i].lo, t);
        hi = lerp(limits[i - 1].hi, limits[i].hi, t);
        return;
    }
    lo = limits.back().lo;
    hi = limits.back().hi;
}

// --------------------------------------------------------------- Signal ----

bool Signal::group_in_phase(int group, int p) const {
    for (int g : phases[p].groups) if (g == group) return true;
    return false;
}

Light Signal::light(int group) const {
    if (!group_in_phase(group, phase)) return Light::Red;
    const double green = phases[phase].green * time_scale;
    if (t < green) return Light::Green;
    // A group that stays green in the next phase does not blink through amber.
    const int next = (phase + 1) % static_cast<int>(phases.size());
    if (group_in_phase(group, next) && phases.size() > 1) return Light::Green;
    return t < green + yellow ? Light::Yellow : Light::Red;
}

double Signal::remaining(int group) const {
    if (locked) return -1;
    const Light l = light(group);
    const double green = phases[phase].green * time_scale;
    if (l == Light::Green && t < green) return green - t;
    if (l == Light::Yellow) return green + yellow - t;
    double r = phase_length(phase) - t;
    const int n = static_cast<int>(phases.size());
    for (int k = 1; k <= n; ++k) {
        const int p = (phase + k) % n;
        if (group_in_phase(group, p) != (l == Light::Green)) return r;
        r += phase_length(p);
    }
    return r;
}

// -------------------------------------------------------------- Network ----

int Network::add_road(const std::vector<Vec2>& pts, const std::vector<double>& yaw, int lanes, double lane_w, double limit) {
    Edge e;
    e.id = static_cast<int>(edges.size());
    e.spine.build(pts, yaw);
    e.lanes = lanes;
    e.width = lanes * lane_w;
    e.speed_limit = limit;
    e.stop_line = e.stop_line_bike = e.length();
    edges.push_back(std::move(e));
    return edges.back().id;
}

int Network::add_line(Vec2 a, Vec2 b, int lanes, double lane_w, double limit) {
    const Vec2 u = (b - a).unit();
    const double yaw = std::atan2(u.y, u.x);
    return add_road({a, b}, {yaw, yaw}, lanes, lane_w, limit);
}

int Network::add_arc(Vec2 c, double r, double a0, double a1, int lanes, double lane_w, double limit) {
    std::vector<Vec2> p;
    std::vector<double> yaw;
    const int n = std::max(8, static_cast<int>(std::abs(a1 - a0) * r / 0.1));
    for (int i = 0; i <= n; ++i) {
        const double a = lerp(a0, a1, static_cast<double>(i) / n);
        p.push_back(c + heading(a) * r);
        yaw.push_back(a + (a1 > a0 ? kPi / 2 : -kPi / 2));
    }
    return add_road(p, yaw, lanes, lane_w, limit);
}

int Network::add_junction(Vec2 center, double radius) {
    Junction j;
    j.id = static_cast<int>(junctions.size());
    j.center = center;
    j.radius = radius;
    junctions.push_back(j);
    return j.id;
}

Curve junction_curve(const Pose& a, const Pose& b) {
    const Vec2 ta = heading(a.yaw), tb = heading(b.yaw), ab = b.p - a.p;
    // Handles reach 0.5523 of the way to where the two tangents meet, which
    // makes a cubic follow a circular arc. Near-straight paths use a third.
    double ha = ab.norm() / 3, hb = ha;
    const double cr = ta.cross(tb);
    if (std::abs(cr) > 0.2) {
        const double ka = ab.cross(tb) / cr, kb = ab.cross(ta) / cr;
        if (ka > 0.5 && kb > 0.5) { ha = ka * 0.5523; hb = kb * 0.5523; }
    }
    const Vec2 p1 = a.p + ta * ha, p2 = b.p - tb * hb;
    Curve c;
    auto& [pts, yaw] = c;
    constexpr int kN = 240;
    for (int i = 0; i <= kN; ++i) {
        const double t = static_cast<double>(i) / kN, q = 1 - t;
        pts.push_back(a.p * (q * q * q) + p1 * (3 * q * q * t) + p2 * (3 * q * t * t) + b.p * (t * t * t));
        const Vec2 v = (p1 - a.p) * (3 * q * q) + (p2 - p1) * (6 * q * t) + (b.p - p2) * (3 * t * t);
        yaw.push_back(std::atan2(v.y, v.x));
    }
    yaw.front() = a.yaw;
    yaw.back() = b.yaw;
    return c;
}

double Curve::min_radius() const {
    double most = 1e-4;  // measured over a metre or so, as a vehicle would feel it
    for (std::size_t i = 0, j = 0; i < pts.size(); ++i) {
        while (j < pts.size() && (pts[j] - pts[i]).norm() < 1.0) ++j;
        if (j == pts.size()) break;
        most = std::max(most, std::abs(wrap_angle(yaw[j] - yaw[i])) / (pts[j] - pts[i]).norm());
    }
    return 1 / most;
}

int Network::connect(int jn, int from, int l0, int l1, int to, int m0, Turn turn, int priority, int group) {
    const double lw = edges[from].lane_width(), lw2 = edges[to].lane_width();
    const int n = l1 - l0 + 1;
    const double din = -edges[from].width / 2 + (l0 + n / 2.0) * lw;
    const double dout = -edges[to].width / 2 + (m0 + n / 2.0) * lw2;
    const Curve c = junction_curve(edges[from].spine.eval(edges[from].length(), din), edges[to].spine.eval(0, dout));
    return connect_along(jn, from, l0, l1, to, m0, c.pts, c.yaw, turn, priority, group);
}

int Network::connect_along(int jn, int from, int l0, int l1, int to, int m0, const std::vector<Vec2>& pts, const std::vector<double>& yaw, Turn turn, int priority, int group) {
    const double lw = edges[from].lane_width(), lw2 = edges[to].lane_width();
    const int n = l1 - l0 + 1;
    const double din = -edges[from].width / 2 + (l0 + n / 2.0) * lw;
    const double dout = -edges[to].width / 2 + (m0 + n / 2.0) * lw2;
    const int id = add_road(pts, yaw, n, std::min(lw, lw2), std::min(edges[from].speed_limit, edges[to].speed_limit));
    Edge& e = edges[id];
    e.connector = true;
    e.junction = jn;
    e.from = from;
    e.to = to;
    e.turn = turn;
    e.priority = priority;
    e.signal_group = group;
    const double za = edges[from].spine.eval(edges[from].length(), 0).z, zb = edges[to].spine.eval(0, 0).z, len = e.length();
    e.spine.set_height([=](double s) { return lerp(za, zb, s / len); });
    e.links.push_back({to, -dout, turn});
    edges[from].links.push_back({id, din, turn});
    edges[from].end_junction = jn;
    edges[to].start_junction = jn;
    Junction& j = junctions[jn];
    j.connectors.push_back(id);
    if (std::find(j.approaches.begin(), j.approaches.end(), from) == j.approaches.end()) j.approaches.push_back(from);
    if (std::find(j.exits.begin(), j.exits.end(), to) == j.exits.end()) j.exits.push_back(to);
    j.group_count = std::max(j.group_count, group + 1);
    return id;
}

void Network::find_conflicts() {
    for (const Junction& j : junctions) find_conflicts(j.id, 0);
}

void Network::find_conflicts(int junction, int first) {
    // Slices of each path, slightly narrowed so that neighbouring lanes that
    // merely touch are not a conflict.
    struct Path { std::vector<Obb> slices; Aabb box; };
    const std::vector<int>& list = junctions[junction].connectors;
    std::vector<Path> paths(list.size());
    for (std::size_t i = 0; i < list.size(); ++i) {
        const Edge& e = edges[list[i]];
        for (double s = 0; s <= e.length(); s += 0.5) {
            const Pose p = e.spine.eval(s, 0);
            paths[i].slices.push_back({p.p, heading(p.yaw), 0.3, e.width / 2 - 0.35, 0});
            paths[i].box.add(p.p, e.width / 2 + 1);
        }
    }
    for (std::size_t i = 0; i < list.size(); ++i) {
        for (std::size_t j = 0; j < list.size(); ++j) {
            Edge& ea = edges[list[i]];
            const Edge& eb = edges[list[j]];
            if (i == j || ea.from == eb.from || (ea.id < first && eb.id < first)) continue;
            const Aabb &p = paths[i].box, &q = paths[j].box;
            if (p.x0 > q.x1 || q.x0 > p.x1 || p.y0 > q.y1 || q.y0 > p.y1) continue;
            const double r = (ea.width + eb.width) / 2 + 1;
            int s0 = -1, s1 = -1, o0 = 1 << 30, o1 = -1;
            for (int s = 0; s < static_cast<int>(paths[i].slices.size()); ++s) {
                const Obb& a = paths[i].slices[s];
                for (int o = 0; o < static_cast<int>(paths[j].slices.size()); ++o) {
                    const Obb& b = paths[j].slices[o];
                    const Vec2 d = a.c - b.c;
                    if (d.dot(d) > r * r || !obb_sat(a, b).overlap) continue;
                    if (s0 < 0) s0 = s;
                    s1 = s;
                    o0 = std::min(o0, o);
                    o1 = std::max(o1, o);
                }
            }
            if (s1 >= 0) ea.conflicts.push_back({eb.id, s0 * 0.5, s1 * 0.5, o0 * 0.5, o1 * 0.5});
        }
    }
}

// One backwards Dijkstra per destination gives every edge its next step to it.
void Network::build_row(std::size_t row) {
    const std::size_t n = edges.size();
    const bool heavy = row % 2;
    const int target = targets_[row / 2];
    auto& cost = cost_;
    cost.assign(n, std::numeric_limits<double>::infinity());
    int* next = route_.data() + row * n;
    std::fill(next, next + n, -1);
    using Q = std::pair<double, int>;
    std::priority_queue<Q, std::vector<Q>, std::greater<>> q;
    cost[target] = 0;
    q.push({0, target});
    while (!q.empty()) {
        const auto [c, e] = q.top();
        q.pop();
        if (c > cost[e] || !enterable(e)) continue;  // whoever is on a closed street may leave it, nobody may enter
        for (int p : edges[e].incoming) {
            double extra = edges[p].turn == Turn::Left && edges[p].connector ? 6.0 : 0.0;
            if (heavy && edges[p].tight) extra += 300;
            // Side streets are for getting somewhere, not for driving through.
            const double pace = edges[p].rank < 2.6 ? 0.6 : 1.0;
            const double nc = c + std::max(edges[p].delay, edges[p].length() / (edges[p].speed_limit * pace)) + extra;
            if (nc >= cost[p]) continue;
            cost[p] = nc;
            for (std::size_t l = 0; l < edges[p].links.size(); ++l)
                if (edges[p].links[l].to == e) next[p] = static_cast<int>(l);
            q.push({nc, p});
        }
    }
    next[target] = -1;  // a round trip is not a way to get where one already is
}

void Network::rewire() {
    for (Edge& e : edges) e.incoming.clear();
    for (const Edge& e : edges)
        for (const Link& l : e.links) edges[l.to].incoming.push_back(e.id);
    sinks_.clear();
    for (const Edge& e : edges) if (e.links.empty() && e.flow == Flow::Open) sinks_.push_back(e.id);
    set_targets(std::move(wanted_targets_));
    find_circles();
}

void Network::set_targets(std::vector<int> streets) {
    wanted_targets_ = std::move(streets);
    targets_ = sinks_;
    for (int t : wanted_targets_) if (std::find(targets_.begin(), targets_.end(), t) == targets_.end()) targets_.push_back(t);
    target_index_.assign(edges.size(), -1);
    for (std::size_t k = 0; k < targets_.size(); ++k) target_index_[targets_[k]] = static_cast<int>(k);
    route_.assign(2 * targets_.size() * edges.size(), -1);
    next_row_ = 0;
    for (std::size_t row = 0; row < 2 * targets_.size(); ++row) build_row(row);
}

void Network::refresh_routes(int rows) {
    for (int k = 0; k < rows && !targets_.empty(); ++k) {
        next_row_ = (next_row_ + 1) % (2 * targets_.size());
        build_row(next_row_);
    }
}

std::vector<int> Network::stranded() const {
    std::vector<char> ok(edges.size(), 0);
    std::vector<int> open;
    for (const Edge& e : edges) if (e.links.empty() && e.flow == Flow::Open) { open.push_back(e.id); ok[e.id] = 1; }
    while (!open.empty()) {
        const int e = open.back();
        open.pop_back();
        if (!enterable(e)) continue;
        for (int p : edges[e].incoming) if (!ok[p]) { ok[p] = 1; open.push_back(p); }
    }
    std::vector<int> bad;
    for (const Edge& e : edges) if (!e.connector && !e.links.empty() && !ok[e.id]) bad.push_back(e.id);
    return bad;
}

void Network::measure(Edge& e) const {
    e.max_curvature = 0;
    for (const auto& s : e.spine.samples()) e.max_curvature = std::max(e.max_curvature, std::abs(s.curvature));
    e.tight = e.connector && e.max_curvature > 1 / 6.0;
}

int Network::add_reverse(int edge) {
    if (edges[edge].rev >= 0) return edges[edge].rev;
    std::vector<Vec2> pts;
    std::vector<double> yaw, z;
    const auto& from = edges[edge].spine.samples();
    for (auto it = from.rbegin(); it != from.rend(); ++it) { pts.push_back(it->p); yaw.push_back(wrap_angle(it->yaw + kPi)); z.push_back(it->z); }
    const int id = add_road(pts, yaw, edges[edge].lanes, edges[edge].lane_width(), edges[edge].speed_limit);
    const int street = edges[edge].twin, first = id + 1;
    {
        Edge &e = edges[id], &o = edges[edge];
        const double len = o.length();
        e.spine.set_height([&](double s) { return edges[edge].spine.eval(len - s, 0).z; });
        e.name = o.name; e.rank = o.rank; e.yields = o.yields; e.pull = o.pull;
        e.rev = edge; e.reversed = true; o.rev = id;
        e.flow = Flow::Shut; e.wanted = false;
        for (auto l = o.built.rbegin(); l != o.built.rend(); ++l) e.built.push_back({len - l->s, -l->hi, -l->lo});
        e.limits = e.built;
        measure(e);
    }
    // Not back into the street one comes from, whichever ribbon of it, and not
    // round a corner that nothing could take.
    const auto joins = [&](int a, int b) {
        const int x = a == id ? b : a;
        if (x == id || x == edge || (street >= 0 && (x == street || x == edges[street].rev))) return false;
        const Pose p = edges[a].spine.eval(edges[a].length(), 0), q = edges[b].spine.eval(0, 0);
        return std::abs(wrap_angle(q.yaw - p.yaw)) < 2.7 && junction_curve(p, q).min_radius() > 3.5;
    };
    const int j0 = edges[edge].end_junction, j1 = edges[edge].start_junction;
    edges[id].start_junction = j0;
    edges[id].end_junction = j1;
    if (j0 >= 0) {
        const std::vector<int> in = junctions[j0].approaches;
        for (int a : in) if (joins(a, id)) wire_approach(*this, j0, a, {id});
    }
    if (j1 >= 0) {
        std::vector<int> outs;
        for (int x : junctions[j1].exits) if (joins(id, x)) outs.push_back(x);
        if (!outs.empty()) wire_approach(*this, j1, id, outs);
    }
    for (std::size_t k = first; k < edges.size(); ++k) measure(edges[k]);
    for (int j : {j0, j1 == j0 ? -1 : j1}) {
        if (j < 0) continue;
        find_conflicts(j, first);
        set_priorities(*this, j);
    }
    // Stop short of the zebra, like the other approaches there.
    if (j1 >= 0) {
        Edge& e = edges[id];
        double back = 1;
        for (int a : junctions[j1].approaches) if (a != id) back = std::max(back, std::min(12.0, edges[a].length() - edges[a].stop_line));
        e.stop_line = e.stop_line_bike = std::max(e.length() * 0.5, e.length() - back);
        e.crossing = back > 3;
    }
    return id;
}

void Network::finalize() {
    for (Edge& e : edges) { measure(e); e.built = e.limits; }
    find_conflicts();
    rewire();
    index_furniture();
    bounds_ = {};
    for (const Edge& e : edges)
        for (const auto& s : e.spine.samples()) bounds_.add(s.p, e.width);
}

void Network::index_furniture() {
    for (Edge& e : edges) { e.crosswalks.clear(); e.stops.clear(); }
    for (std::size_t i = 0; i < crosswalks.size(); ++i)
        for (const CrosswalkStop& s : crosswalks[i].stops) edges[s.edge].crosswalks.push_back(static_cast<int>(i));
    for (std::size_t i = 0; i < bus_stops.size(); ++i) edges[bus_stops[i].edge].stops.push_back(static_cast<int>(i));
}

int Network::locate(Vec2 p, double& s, double& d, bool include_connectors) const {
    int best = -1;
    double best_abs = 1e18;
    bool best_open = false;
    for (const Edge& e : edges) {
        if (e.connector && !include_connectors) continue;
        // Of two ribbons on the same asphalt the one in use counts.
        const bool open = e.connector || e.flow != Flow::Shut;
        if (best_open && !open) continue;
        const Vec2 q = e.spine.project(p);
        const Pose at = e.spine.eval(q.x, q.y);
        if ((at.p - p).norm() > 0.3) continue;  // beyond an end
        double lo, hi;
        e.bounds(q.x, lo, hi);
        // A closed lane is still road: cones stand on it, although nobody may drive there.
        if (q.y < std::min(lo, -e.width / 2) - 0.2 || q.y > std::max(hi, e.width / 2) + 0.2) continue;
        if (std::abs(q.y) < best_abs || (open && !best_open)) { best_abs = std::abs(q.y); best = e.id; s = q.x; d = q.y; best_open = open; }
    }
    return best;
}

}  // namespace sim
