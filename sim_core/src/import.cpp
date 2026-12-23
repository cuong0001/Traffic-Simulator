// Step two of an import: the street graph gets width, junctions and rules, and
// becomes a World with traffic.
//
// Vocabulary: a Chain is a street between two places where something happens. A
// Run is one direction of travel along one or more chains, and becomes an Edge. A
// cluster is a set of nodes close enough together to be one junction.
#include <numeric>
#include <queue>
#include <unordered_map>

#include "import_graph.hpp"
#include "sim_core/wiring.hpp"

namespace sim {

namespace {
using namespace import;

constexpr double kMedian = 0.5;       // m of paint between opposing lanes
constexpr double kMostInflow = 88;  // vehicles per minute at normal demand, whatever the size of the map
constexpr double kLoop = 8.0;         // m: radius of the turning loop at a dead end
constexpr double kLoopReach = 21.0;   // m of street the loop takes up
constexpr double kArc = 9.0;          // m between two arms of a roundabout for them to stay apart
constexpr double kLitRing = 250;      // m round a roundabout from which its lights are of any use
constexpr double kEntry = 22.0;       // m a street needs so that a truck can appear on it
constexpr double kLift = 6.2;         // m between the decks of a crossing on two levels
constexpr double kRamp = 0.09;        // steepest slope up to it

// Evenly spaced points with rounded corners. `at` receives the distance along
// the original line, so that things measured on that can be found on this.
Line rounded(const Line& l, double r_max, std::vector<double>* at = nullptr) {
    Line out;
    std::vector<double> pos;
    const auto put = [&](Vec2 p, double s) {
        if (!out.empty() && (p - out.back()).norm() < 0.05) return;
        out.push_back(p);
        pos.push_back(s);
    };
    double s0 = 0;
    Vec2 from = l.front();
    for (std::size_t i = 1; i < l.size(); ++i) {
        const Vec2 d = l[i] - l[i - 1], u = d.unit();
        const double len = d.norm(), start = (from - l[i - 1]).norm();
        double cut = 0, turn = 0;
        Vec2 w;
        if (i + 1 < l.size()) {
            w = (l[i + 1] - l[i]).unit();
            turn = std::atan2(u.cross(w), u.dot(w));
            const double t = std::tan(std::abs(turn) / 2);
            cut = std::min({r_max * t, 0.48 * len, 0.48 * (l[i + 1] - l[i]).norm()});
            if (std::abs(turn) < 0.01) cut = 0;
        }
        for (double s = start; s < len - cut; s += 0.5) put(l[i - 1] + u * s, s0 + s);
        if (cut > 0) {
            const double r = cut / std::tan(std::abs(turn) / 2), side = turn > 0 ? 1 : -1;
            const Vec2 a = l[i] - u * cut, c = a - u.right() * (r * side);
            const int n = std::max(2, static_cast<int>(std::ceil(r * std::abs(turn) / 0.5)));
            const double yaw = std::atan2(u.y, u.x);
            for (int k = 0; k <= n; ++k) {
                const double q = static_cast<double>(k) / n;
                put(c + heading(yaw + turn * q).right() * (r * side), s0 + len - cut + 2 * cut * q);
            }
            from = l[i] + w * cut;
        } else {
            from = l[i];
        }
        s0 += len;
    }
    if ((out.back() - l.back()).norm() < 0.2) { out.pop_back(); pos.pop_back(); }
    out.push_back(l.back());
    pos.push_back(s0);
    if (at) *at = pos;
    return out;
}

std::vector<double> yaws_of(const Line& p) {
    std::vector<double> yaw(p.size());
    for (std::size_t i = 0; i < p.size(); ++i) {
        const Vec2 d = p[std::min(i + 1, p.size() - 1)] - p[i ? i - 1 : 0];
        yaw[i] = std::atan2(d.y, d.x);
    }
    return yaw;
}

// A smooth curve between two poses, as Network::connect draws it but free of edges.
Line curve(Vec2 a, Vec2 ta, Vec2 b, Vec2 tb) {
    const double h = (b - a).norm() / 3;
    const Vec2 p1 = a + ta * h, p2 = b - tb * h;
    const int n = std::max(2, static_cast<int>((b - a).norm() / 0.5));
    Line l;
    for (int i = 0; i <= n; ++i) {
        const double t = static_cast<double>(i) / n, q = 1 - t;
        l.push_back(a * (q * q * q) + p1 * (3 * q * q * t) + p2 * (3 * q * t * t) + b * (t * t * t));
    }
    return l;
}

//                    bike  car   van   bus   truck emergency
constexpr Mix kArterial{0.24, 0.48, 0.14, 0.05, 0.09, 0};
constexpr Mix kStreet{0.32, 0.50, 0.15, 0.015, 0.015, 0};
constexpr Mix kLane{0.42, 0.48, 0.10, 0, 0, 0};

class Builder {
public:
    Builder(const MapSpec& spec, StreetGraph& graph, Scenario& sc, ImportReport& rep) : spec_(spec), g_(graph), sc_(sc), w_(*sc.world), n_(sc.world->net), rep_(rep) {}

    void build() {
        classify();
        make_runs();
        merge_junctions();
        find_heights();
        shape_runs();
        separate();
        even_out();
        plan_moves();
        widen_turns();
        make_edges();
        for (int k = 0; k < 6 && drop_useless_lanes(); ++k) make_edges();
        make_junctions();
        w_.adaptive = true;
        w_.start();
        make_signals();
        make_stops();
        make_portals();
        describe();
    }

private:
    enum Kind : char { Dead, Portal, Loop, Fork, Joint };
    struct Leg { int chain, dir; };  // dir 0: from a to b
    struct Run {
        std::vector<Leg> legs;
        int from = -1, to = -1, twin = -1, edge = -1;
        double len = 0, lane_w = 3.5, speed = 8.3, rank = 2, shift = 0;
        int lanes = 1;
        std::string name;
        bool ring = false, alive = true;
        Line pts;
        std::vector<double> z;
        double width() const { return lanes * lane_w; }
    };

    const Chain& chain(int c) const { return g_.chains[c]; }
    int find(int n) { while (group_[n] != n) n = group_[n] = group_[group_[n]]; return n; }
    double& trim_start(const Run& r) { return trim_[r.legs.front().chain][r.legs.front().dir]; }
    double& trim_end(const Run& r) { return trim_[r.legs.back().chain][1 - r.legs.back().dir]; }
    double rest(const Run& r) { return r.len - trim_start(r) - trim_end(r); }

    // ------------------------------------------------------------ topology ----

    // A fork is where a two-way road parts into its two carriageways: no choice is
    // made there, so it is part of the road and not a junction.
    void classify() {
        const int n = static_cast<int>(g_.nodes.size());
        kind_.assign(n, Dead);
        fork_.assign(n, {-1, -1, -1});
        for (int i = 0; i < n; ++i) {
            const Node& v = g_.nodes[i];
            if (!v.alive()) continue;
            kind_[i] = v.portal ? Portal : (v.ends.size() == 1 ? Loop : Joint);
            if (v.portal || v.ends.size() != 3) continue;
            int two = -1, in = -1, out = -1;
            for (int c : v.ends) {
                if (chain(c).ring || chain(c).a == chain(c).b) two = -9;
                else if (!chain(c).oneway()) two = two == -1 ? c : -9;
                else (chain(c).b == i ? in : out) = c;
            }
            if (two < 0 || in < 0 || out < 0) continue;
            const Vec2 t = g_.leaving(two, chain(two).a == i ? 0 : 1), a = g_.leaving(in, 1), b = g_.leaving(out, 0);
            if (a.dot(t) > -0.5 || b.dot(t) > -0.5) continue;
            kind_[i] = Fork;
            fork_[i] = {two, in, out};
        }
        group_.resize(n);
        std::iota(group_.begin(), group_.end(), 0);
        trim_.assign(g_.chains.size(), {0.0, 0.0});
        cap_.assign(g_.chains.size(), {1e9, 1e9});
        internal_.assign(g_.chains.size(), 0);
    }

    void make_runs() {
        std::map<std::pair<int, int>, int> of;  // chain and direction to run
        for (int c = 0; c < static_cast<int>(g_.chains.size()); ++c) {
            if (!chain(c).alive) continue;
            for (int dir = 0; dir < (chain(c).oneway() ? 1 : 2); ++dir) {
                const int start = dir ? chain(c).b : chain(c).a;
                if (kind_[start] == Fork) continue;
                Run r;
                r.from = start;
                Leg leg{c, dir};
                for (;;) {
                    r.legs.push_back(leg);
                    r.len += chain(leg.chain).len;
                    const int end = leg.dir ? chain(leg.chain).a : chain(leg.chain).b;
                    if (kind_[end] != Fork || r.legs.size() > 40) { r.to = end; break; }
                    const auto& f = fork_[end];
                    const int next = leg.chain == f[0] ? f[2] : f[0];
                    leg = {next, chain(next).a == end ? 0 : 1};
                }
                // The longest leg speaks for the run.
                const Leg& main = *std::max_element(r.legs.begin(), r.legs.end(), [&](const Leg& x, const Leg& y) { return chain(x.chain).len < chain(y.chain).len; });
                const Chain& m = chain(main.chain);
                r.lanes = main.dir ? m.at.bwd : m.at.fwd;
                r.lane_w = m.at.lane_w;
                r.speed = m.at.speed;
                r.rank = m.at.rank;
                r.name = m.at.name;
                r.ring = m.ring;
                for (const Leg& l : r.legs) of[{l.chain, l.dir}] = static_cast<int>(runs_.size());
                runs_.push_back(std::move(r));
            }
        }
        for (Run& r : runs_) {
            double most = 0;
            for (const Leg& l : r.legs) {
                const auto it = of.find({l.chain, 1 - l.dir});
                if (it != of.end() && chain(l.chain).len > most) { most = chain(l.chain).len; r.twin = it->second; }
            }
        }
    }

    // ------------------------------------------------- how big a junction is ----

    struct Arm { int chain, end; Vec2 p, u; double h, angle; bool in, out; };

    // Every road that ends at these nodes, counter-clockwise. `inner` adds the roads
    // swallowed by the junction: they take up space too.
    std::vector<Arm> arms_of(const std::vector<int>& members, bool inner) {
        Vec2 centre;
        for (int n : members) centre = centre + g_.nodes[n].p * (1.0 / members.size());
        std::vector<Arm> arms;
        for (int n : members)
            for (int c = 0, k = 0; k < g_.degree(n); ++k) {
                c = g_.nodes[n].ends[k];
                if (internal_[c] && !inner) continue;
                // A chain that returns to the same node is listed twice, once per end.
                const bool twice = chain(c).a == chain(c).b;
                const int end = twice ? (std::find(g_.nodes[n].ends.begin(), g_.nodes[n].ends.end(), c) - g_.nodes[n].ends.begin() == k ? 0 : 1) : (chain(c).a == n ? 0 : 1);
                Arm a{c, end, g_.nodes[n].p, g_.leaving(c, end), chain(c).half_width(), 0, g_.arrives(c, end), g_.leaves(c, end)};
                const Vec2 far = a.p + a.u * 20 - centre;
                a.angle = std::atan2(far.y, far.x);
                arms.push_back(a);
            }
        std::sort(arms.begin(), arms.end(), [](const Arm& a, const Arm& b) { return a.angle != b.angle ? a.angle < b.angle : a.chain < b.chain; });
        return arms;
    }

    // Cuts every arm back to where its kerbs have parted from its neighbours' and
    // a corner of a usable radius fits in between.
    void trim_cluster(const std::vector<int>& members) {
        std::map<std::pair<int, int>, double> need;
        trim_between(arms_of(members, false), need);
        if (members.size() > 1) for (int n : members) trim_between(arms_of({n}, true), need);
        for (const auto& [arm, t] : need)
            if (!internal_[arm.first]) trim_[arm.first][arm.second] = std::min(t, cap_[arm.first][arm.second]);
    }

    void trim_between(const std::vector<Arm>& arms, std::map<std::pair<int, int>, double>& all) {
        const int n = static_cast<int>(arms.size());
        std::vector<double> need(n, 2.5);
        // Where one road parts into several nobody crosses anybody: the branches
        // may still share the road where they begin.
        const bool parting = std::count_if(arms.begin(), arms.end(), [](const Arm& a) { return a.in; }) == 1;
        for (int i = 0; i < n && n > 1; ++i) {
            const int j = (i + 1) % n;
            const Arm &a = arms[i], &b = arms[j];  // b is the next one counter-clockwise
            double phi = std::atan2(a.u.cross(b.u), a.u.dot(b.u));
            if (phi <= 0) phi += 2 * kPi;
            if (phi > kPi - 0.12) continue;
            const Vec2 ka = a.p - a.u.right() * a.h, kb = b.p + b.u.right() * b.h;  // the kerbs that face each other
            const double cr = a.u.cross(b.u);
            double ta = 24, tb = 24;
            if (std::abs(cr) > 0.12) {
                ta = (kb - ka).cross(b.u) / cr;
                tb = (kb - ka).cross(a.u) / cr;
            } else if ((b.p - a.p).dot(a.u.right() * -1.0) > a.h + b.h) {
                ta = tb = 0;  // side by side with a gap
            }
            // Driving on the right, only traffic from a into b turns round this corner.
            const bool used = a.in && b.out && phi > 0.65;
            const bool small = std::min(a.h, b.h) < 4 || (chain(a.chain).ring || chain(b.chain).ring);
            const double corner = (used ? (small ? 5.0 : 6.5) : 1.0) / std::tan(phi / 2);
            const double share = parting && !a.in && !b.in ? 0.35 : 1.0;
            // A ring runs on past its arms: only a corner that somebody turns takes
            // a piece out of it, and an arm reaches as far as the kerb of the ring.
            const bool ra = chain(a.chain).ring, rb = chain(b.chain).ring;
            if (ra && rb) continue;
            // An arm that comes in at a slant lies on the ring for a while.
            if ((ra || rb) && phi < kPi / 2) {
                double& t = need[ra ? i : j];
                t = std::max(t, std::min(((ra ? a.h : b.h) - 0.5) / std::tan(phi), 14.0));
            }
            if (!ra || used) need[i] = std::max(need[i], std::min(share * (ta + corner), ra ? 11.0 : 34.0));
            if (!rb || used) need[j] = std::max(need[j], std::min(share * (tb + corner), rb ? 11.0 : 34.0));
        }
        for (int i = 0; i < n; ++i) {
            double& t = all[{arms[i].chain, arms[i].end}];
            t = std::max(t, need[i]);
        }
    }

    bool on_ring(int n) const { return std::any_of(g_.nodes[n].ends.begin(), g_.nodes[n].ends.end(), [&](int c) { return chain(c).ring; }); }

    double needed(const Run& r) const { return r.ring ? 5.0 : (r.rank >= 3.5 ? 15.0 : 11.0); }

    // Two junctions with no room for a vehicle between them are one junction.
    void merge_junctions() {
        const int n = static_cast<int>(g_.nodes.size());
        std::vector<std::vector<int>> members(n);
        for (int i = 0; i < n; ++i) {
            if (kind_[i] == Joint) members[i] = {i};
            if (kind_[i] == Loop) trim_[g_.nodes[i].ends[0]][chain(g_.nodes[i].ends[0]).a == i ? 0 : 1] = kLoopReach;
        }
        for (int i = 0; i < n; ++i) if (!members[i].empty()) trim_cluster(members[i]);
        std::vector<char> settled(runs_.size(), 0);
        for (int guard = 0; guard < 2000; ++guard) {
            int worst = -1;
            double least = 0;
            for (int k = 0; k < static_cast<int>(runs_.size()); ++k) {
                Run& r = runs_[k];
                if (!r.alive || settled[k] || kind_[r.from] == Portal || kind_[r.to] == Portal) continue;
                const double lack = rest(r) - needed(r);
                if (lack < least) { least = lack; worst = k; }
            }
            if (worst < 0) break;
            Run& r = runs_[worst];
            const int x = find(r.from), y = find(r.to);
            bool merge = kind_[r.from] == Joint && kind_[r.to] == Joint;
            // Every arm of a roundabout keeps a mouth of its own, or those who wait
            // to get in would stand in the way of those who want to get out.
            if ((r.ring || on_ring(r.from) != on_ring(r.to)) && r.len > kArc) merge = false;
            if (merge && x != y) {
                double extent = 0;
                for (int p : members[x]) for (int q : members[y]) extent = std::max(extent, (g_.nodes[p].p - g_.nodes[q].p).norm());
                merge = extent < (r.rank >= 3.5 || r.ring ? 62 : 36);
            }
            if (!merge) {
                // Too far apart to be one: both give up some of their corners.
                const double sum = trim_start(r) + trim_end(r), k = std::clamp((r.len - std::min(needed(r), 0.4 * r.len)) / sum, 0.1, 1.0);
                for (double* t : {&cap_[r.legs.front().chain][r.legs.front().dir], &cap_[r.legs.back().chain][1 - r.legs.back().dir]}) *t = std::min(*t, 1e8);
                cap_[r.legs.front().chain][r.legs.front().dir] = trim_start(r) *= k;
                cap_[r.legs.back().chain][1 - r.legs.back().dir] = trim_end(r) *= k;
                settled[worst] = 1;
                continue;
            }
            if (x != y) {
                group_[y] = x;
                members[x].insert(members[x].end(), members[y].begin(), members[y].end());
                std::sort(members[x].begin(), members[x].end());
                members[y].clear();
            }
            for (const Leg& l : r.legs) internal_[l.chain] = 1;
            for (Run& q : runs_)
                if (std::any_of(q.legs.begin(), q.legs.end(), [&](const Leg& l) { return internal_[l.chain]; })) q.alive = false;
            trim_cluster(members[x]);
        }
        members_ = std::move(members);
        // Slip roads that leave a junction and return to it are part of it.
        for (Run& r : runs_)
            if (r.alive && kind_[r.from] == Joint && kind_[r.to] == Joint && find(r.from) == find(r.to) && r.len < 130 && !r.ring) {
                r.alive = false;
                ++rep_.folded_slips;
            }
        // One roundabout has one number of lanes all the way round.
        std::map<int, std::array<double, 5>> votes;
        for (const Run& r : runs_) if (r.alive && r.ring) votes[0][r.lanes] += r.len;
        for (auto& [k, v] : votes) {
            const int lanes = std::min(3, static_cast<int>(std::max_element(v.begin(), v.end()) - v.begin()));
            for (Run& r : runs_) if (r.ring) r.lanes = lanes;
        }
    }

    // -------------------------------------------------------------- heights ----

    // Where roads cross without meeting, one of them is lifted (or, in a tunnel,
    // lowered) and ramps down along the network on both sides.
    void find_heights() {
        const int n = static_cast<int>(g_.chains.size());
        std::vector<Aabb> box(n);
        for (int c = 0; c < n; ++c) for (Vec2 p : chain(c).pts) box[c].add(p, 1);
        height_.resize(n);
        for (int c = 0; c < n; ++c) height_[c].assign(static_cast<std::size_t>(chain(c).len / 2) + 2, 0.0);
        const auto level_at = [&](int c, double s) { for (const Span& k : chain(c).spans) if (s <= k.s1) return k.level; return chain(c).spans.back().level; };
        struct Cross { int over, under; double so, su, angle; int lo, lu; };
        std::vector<Cross> found;
        for (int a = 0; a < n; ++a) {
            if (!chain(a).alive) continue;
            for (int b = a + 1; b < n; ++b) {
                if (!chain(b).alive || box[a].x0 > box[b].x1 || box[b].x0 > box[a].x1 || box[a].y0 > box[b].y1 || box[b].y0 > box[a].y1) continue;
                const Line &p = chain(a).pts, &q = chain(b).pts;
                double sa = 0;
                for (std::size_t i = 1; i < p.size(); ++i) {
                    const Vec2 d = p[i] - p[i - 1];
                    double sb = 0;
                    for (std::size_t j = 1; j < q.size(); ++j) {
                        const Vec2 e = q[j] - q[j - 1], o = q[j - 1] - p[i - 1];
                        const double cr = d.cross(e);
                        if (std::abs(cr) > 1e-6) {
                            const double t = o.cross(e) / cr, u = o.cross(d) / cr, xa = sa + t * d.norm(), xb = sb + u * e.norm();
                            // Not where they share an end: that is a junction.
                            const bool joint = (xa < 2 || xa > chain(a).len - 2) && (xb < 2 || xb > chain(b).len - 2);
                            if (t >= 0 && t <= 1 && u >= 0 && u <= 1 && !joint) {
                                const int la = level_at(a, xa), lb = level_at(b, xb);
                                const bool a_over = la != lb ? la > lb : chain(a).at.rank >= chain(b).at.rank;
                                const double ang = std::abs(cr) / (d.norm() * e.norm());
                                found.push_back(a_over ? Cross{a, b, xa, xb, ang, la, lb} : Cross{b, a, xb, xa, ang, lb, la});
                            }
                        }
                        sb += e.norm();
                    }
                    sa += d.norm();
                }
            }
        }
        std::sort(found.begin(), found.end(), [](const Cross& x, const Cross& y) { return x.lo != y.lo ? x.lo < y.lo : x.over < y.over; });
        std::vector<std::vector<double>> up = height_, down = height_;
        const auto hold = [&](std::vector<std::vector<double>>& f, int c, double s, double reach, int level, double h) {
            double s0 = s - reach, s1 = s + reach;
            for (const Span& k : chain(c).spans) if (level && k.level == level && k.s0 <= s && k.s1 >= s) { s0 = std::min(s0, k.s0); s1 = std::max(s1, k.s1); }
            for (std::size_t i = 0; i < f[c].size(); ++i) if (2.0 * i >= s0 - 2 && 2.0 * i <= s1 + 2) f[c][i] = std::max(f[c][i], h);
        };
        const auto spread = [&](std::vector<std::vector<double>>& f) {
            using Q = std::tuple<double, int, int>;
            std::priority_queue<Q> q;
            for (int c = 0; c < n; ++c) if (chain(c).alive) for (int i = 0; i < static_cast<int>(f[c].size()); ++i) if (f[c][i] > 0) q.push({f[c][i], c, i});
            const auto offer = [&](int c, int i, double h) { if (h > f[c][i] + 1e-6) { f[c][i] = h; q.push({h, c, i}); } };
            while (!q.empty()) {
                const auto [h, c, i] = q.top();
                q.pop();
                if (h < f[c][i] - 1e-9) continue;
                const int last = static_cast<int>(f[c].size()) - 1;
                if (i > 0) offer(c, i - 1, h - 2 * kRamp);
                if (i < last) offer(c, i + 1, h - 2 * kRamp);
                for (int end : {0, 1}) {
                    if (i != (end ? last : 0)) continue;
                    for (int o : g_.nodes[end ? chain(c).b : chain(c).a].ends) {
                        if (chain(o).a == (end ? chain(c).b : chain(c).a)) offer(o, 0, h);
                        if (chain(o).b == (end ? chain(c).b : chain(c).a)) offer(o, static_cast<int>(f[o].size()) - 1, h);
                    }
                }
            }
        };
        for (const Cross& x : found) {
            const double reach = (chain(x.over).half_width() + chain(x.under).half_width() + 8) / std::max(0.35, x.angle);
            if (x.lu < 0 && x.lo <= 0) hold(down, x.under, x.su, reach, x.lu, kLift);
            else hold(up, x.over, x.so, reach, x.lo, kLift + up[x.under][std::min(static_cast<std::size_t>(x.su / 2), up[x.under].size() - 1)]);
        }
        if (found.empty()) return;
        spread(up);
        spread(down);
        for (int c = 0; c < n; ++c) for (std::size_t i = 0; i < height_[c].size(); ++i) height_[c][i] = up[c][i] - down[c][i];
        rep_.notes.push_back(std::to_string(found.size()) + " crossing" + (found.size() > 1 ? "s" : "") + " on two levels");
    }

    double height_at(int c, double s) const {
        const auto& h = height_[c];
        const double k = std::clamp(s / 2, 0.0, h.size() - 1.001);
        const std::size_t i = static_cast<std::size_t>(k);
        return lerp(h[i], h[i + 1], k - i);
    }

    // ------------------------------------------------------------- geometry ----

    void shape(Run& r) {
        struct Piece { Line pts; std::vector<double> z; };
        std::vector<Piece> pieces;
        double t0 = kind_[r.from] == Portal ? 0 : trim_start(r), t1 = kind_[r.to] == Portal ? 0 : trim_end(r);
        std::size_t first = 0, last = r.legs.size() - 1;
        while (first < last && t0 > chain(r.legs[first].chain).len - 3) t0 -= chain(r.legs[first++].chain).len;
        while (first < last && t1 > chain(r.legs[last].chain).len - 3) t1 -= chain(r.legs[last--].chain).len;
        t0 = std::max(0.0, t0);
        t1 = std::max(0.0, t1);
        for (std::size_t k = first; k <= last; ++k) {
            const Leg& leg = r.legs[k];
            const Chain& c = chain(leg.chain);
            Line line = c.pts;
            if (leg.dir) std::reverse(line.begin(), line.end());
            std::vector<double> at;
            const double opposite = c.oneway() ? 0 : (r.twin >= 0 ? runs_[r.twin].width() : (leg.dir ? c.at.fwd : c.at.bwd) * c.at.lane_w) + kMedian;
            const Line mid = rounded(line, c.ring ? 60 : 24, &at);
            const std::vector<double> yaw = yaws_of(mid);
            const double from = k == first ? t0 : 0, to = c.len - (k == last ? t1 : 0);
            Piece p;
            for (std::size_t i = 0; i < mid.size(); ++i) {
                if (at[i] < from - 1e-6 || at[i] > to + 1e-6) continue;
                p.pts.push_back(mid[i] + heading(yaw[i]).right() * (opposite / 2 + r.shift));
                p.z.push_back(height_at(leg.chain, leg.dir ? c.len - at[i] : at[i]));
            }
            if (p.pts.size() >= 2) pieces.push_back(std::move(p));
        }
        r.pts.clear();
        r.z.clear();
        for (Piece& p : pieces) {
            if (r.pts.empty()) { r.pts = p.pts; r.z = p.z; continue; }
            // Where a carriageway leaves the shared road its line shifts sideways: blend.
            const std::size_t a = std::min<std::size_t>(16, r.pts.size() / 3), b = std::min<std::size_t>(16, p.pts.size() / 3);
            r.pts.resize(r.pts.size() - a);
            r.z.resize(r.pts.size());
            const std::size_t e = r.pts.size();
            const Vec2 ta = e > 1 ? (r.pts[e - 1] - r.pts[e - 2]).unit() : (p.pts[b] - r.pts[0]).unit();
            const Vec2 tb = (p.pts[std::min(b + 1, p.pts.size() - 1)] - p.pts[b]).unit();
            const Line join = curve(r.pts.back(), ta, p.pts[b], tb);
            const double z0 = r.z.back(), z1 = p.z[b];
            for (std::size_t i = 1; i < join.size(); ++i) { r.pts.push_back(join[i]); r.z.push_back(lerp(z0, z1, static_cast<double>(i) / (join.size() - 1))); }
            r.pts.insert(r.pts.end(), p.pts.begin() + static_cast<std::ptrdiff_t>(b) + 1, p.pts.end());
            r.z.insert(r.z.end(), p.z.begin() + static_cast<std::ptrdiff_t>(b) + 1, p.z.end());
        }
        // A street that starts at the edge of the map must have room for a truck.
        const double lack = kEntry - length_of(r.pts);
        if (r.pts.size() < 2) { r.alive = false; return; }
        if (lack > 0 && kind_[r.from] == Portal) {
            const Vec2 u = (r.pts[0] - r.pts[1]).unit();
            r.pts.insert(r.pts.begin(), r.pts[0] + u * lack);
            r.z.insert(r.z.begin(), r.z[0]);
        } else if (lack > 0 && kind_[r.to] == Portal) {
            const Vec2 u = (r.pts.back() - r.pts[r.pts.size() - 2]).unit();
            r.pts.push_back(r.pts.back() + u * lack);
            r.z.push_back(r.z.back());
        }
    }

    void shape_runs() {
        for (Run& r : runs_) if (r.alive) shape(r);
        for (Run& r : runs_) if (r.alive && length_of(r.pts) < 3) r.alive = false;
    }

    // Mapped lanes can be wider than the space between two mapped roads. Ribbons
    // that would lie on top of each other are narrowed, lose a lane, or move apart.
    void separate() {
        struct Spot { int run; double s; Vec2 p, u; double z; };
        for (int pass = 0; pass < 6; ++pass) {
            std::vector<Spot> spots;
            std::unordered_map<int64_t, std::vector<int>> grid;
            const auto cell = [](double v) { return static_cast<int64_t>(std::floor(v / 16.0)); };
            for (int k = 0; k < static_cast<int>(runs_.size()); ++k) {
                const Run& r = runs_[k];
                if (!r.alive) continue;
                double s = 0, next = 2;
                for (std::size_t i = 1; i < r.pts.size(); ++i) {
                    s += (r.pts[i] - r.pts[i - 1]).norm();
                    if (s < next) continue;
                    next = s + 2;
                    grid[cell(r.pts[i].x) * 100003 + cell(r.pts[i].y)].push_back(static_cast<int>(spots.size()));
                    spots.push_back({k, s, r.pts[i], (r.pts[i] - r.pts[i - 1]).unit(), r.z[i]});
                }
            }
            std::map<std::pair<int, int>, std::pair<double, double>> lack;  // two runs: how much they overlap, and on which side
            std::vector<double> len(runs_.size(), 0);
            for (std::size_t k = 0; k < runs_.size(); ++k) if (runs_[k].alive) len[k] = length_of(runs_[k].pts);
            for (const Spot& a : spots)
                for (int64_t dx = -1; dx <= 1; ++dx) for (int64_t dy = -1; dy <= 1; ++dy) {
                    const auto it = grid.find((cell(a.p.x) + dx) * 100003 + cell(a.p.y) + dy);
                    if (it == grid.end()) continue;
                    for (int q : it->second) {
                        const Spot& b = spots[q];
                        if (b.run <= a.run || std::abs(a.z - b.z) > kLevelClearance) continue;
                        const Vec2 d = b.p - a.p;
                        if (std::abs(d.dot(a.u)) > 1.6 || std::abs(a.u.cross(b.u)) > 0.5) continue;
                        const double over = (runs_[a.run].width() + runs_[b.run].width()) / 2 - std::abs(d.dot(a.u.right()));
                        // Arms of one junction may converge on their last metres.
                        const Run &ra = runs_[a.run], &rb = runs_[b.run];
                        const auto near = [&](int cl) {
                            const auto close = [&](const Run& r, double s, double l) { return (kind_[r.from] == Joint && find(r.from) == cl && s < 12) || (kind_[r.to] == Joint && find(r.to) == cl && l - s < 12); };
                            return close(ra, a.s, len[a.run]) && close(rb, b.s, len[b.run]);
                        };
                        if (over < 0.25 || near(find(ra.from)) || near(find(ra.to))) continue;
                        auto& e = lack[{a.run, b.run}];
                        if (over > e.first) e = {over, d.dot(a.u.right()) > 0 ? 1.0 : -1.0};
                    }
                }
            if (lack.empty()) return;
            std::vector<char> touched(runs_.size(), 0);
            for (const auto& [pair, e] : lack) {
                Run &a = runs_[pair.first], &b = runs_[pair.second];
                if (!a.alive || !b.alive) continue;
                const double room = (a.lane_w - 2.95) * a.lanes + (b.lane_w - 2.95) * b.lanes;
                const auto narrow = [&](Run& r, double w) { r.lane_w = w; if (r.twin >= 0) runs_[r.twin].lane_w = std::min(runs_[r.twin].lane_w, w); };
                ++rep_.narrowed;
                if (room > 0.05) {
                    const double k = std::min(1.0, 2 * e.first / room);
                    narrow(a, lerp(a.lane_w, std::min(a.lane_w, 2.95), k));
                    narrow(b, lerp(b.lane_w, std::min(b.lane_w, 2.95), k));
                } else if (e.first > 1.4 && std::max(a.lanes, b.lanes) > 1) {
                    Run& r = a.lanes >= b.lanes ? a : b;
                    --r.lanes;
                } else if (e.first < 3 && pass < 5) {
                    const bool same = heading(yaws_of(a.pts)[a.pts.size() / 2]).dot(heading(yaws_of(b.pts)[b.pts.size() / 2])) > 0;
                    a.shift -= e.second * (e.first / 2 + 0.05);
                    b.shift += (same ? 1 : -1) * e.second * (e.first / 2 + 0.05);
                } else {
                    Run& r = a.rank < b.rank ? a : b;
                    r.alive = false;
                    if (r.twin >= 0) runs_[r.twin].alive = false;
                    ++rep_.dropped_oneway_traps;
                }
                touched[pair.first] = touched[pair.second] = 1;
            }
            for (std::size_t k = 0; k < runs_.size(); ++k)
                if (runs_[k].alive && (touched[k] || (runs_[k].twin >= 0 && touched[runs_[k].twin]))) shape(runs_[k]);
        }
    }

    // A short piece of a road whose neighbours had to be narrowed is as wide as they
    // are, or it would stick out into the oncoming lanes.
    void even_out() {
        for (Run& r : runs_) {
            if (!r.alive || r.ring || r.twin >= 0 || r.name.empty() || kind_[r.from] != Joint || kind_[r.to] != Joint || length_of(r.pts) > 60) continue;
            const Run *before = nullptr, *after = nullptr;
            const auto along = [](const Run& a, const Run& b) { return (a.pts.back() - a.pts[a.pts.size() - 2]).unit().dot((b.pts[1] - b.pts[0]).unit()) > 0.94; };
            for (const Run& o : runs_) {
                if (!o.alive || o.name != r.name || o.lanes != r.lanes || &o == &r) continue;
                if (kind_[o.to] == Joint && find(o.to) == find(r.from) && along(o, r)) before = &o;
                if (kind_[o.from] == Joint && find(o.from) == find(r.to) && along(r, o)) after = &o;
            }
            if (!before || !after || std::max(before->lane_w, after->lane_w) >= r.lane_w) continue;
            r.lane_w = std::max(before->lane_w, after->lane_w);
            r.shift = (before->shift + after->shift) / 2;
            shape(r);
        }
    }

    // ---------------------------------------------------- who may go where ----

    // Nodes of a junction reachable from `n` along its inner roads, with the way there.
    std::map<int, std::vector<Leg>> inside(int n) const {
        std::map<int, std::vector<Leg>> seen{{n, {}}};
        std::vector<int> todo{n};
        for (std::size_t i = 0; i < todo.size(); ++i) {
            const int at = todo[i];
            for (int c : g_.nodes[at].ends) {
                if (!internal_[c]) continue;
                for (int dir : {0, 1}) {
                    if ((dir ? chain(c).b : chain(c).a) != at || (dir && chain(c).oneway())) continue;
                    const int to = dir ? chain(c).a : chain(c).b;
                    if (seen.count(to)) continue;
                    auto way = seen[at];
                    way.push_back({c, dir});
                    seen[to] = way;
                    todo.push_back(to);
                }
            }
        }
        return seen;
    }

    void plan_moves() {
        moves_.assign(runs_.size(), {});
        for (;;) {
            for (std::size_t i = 0; i < runs_.size(); ++i) {
                moves_[i].clear();
                const Run& in = runs_[i];
                if (!in.alive || kind_[in.to] == Portal) continue;
                if (kind_[in.to] == Loop) { if (in.twin >= 0 && runs_[in.twin].alive) moves_[i].push_back(in.twin); continue; }
                const auto reach = inside(in.to);
                const Vec2 a = (in.pts.back() - in.pts[in.pts.size() - 2]).unit();
                std::vector<int> back;
                for (std::size_t o = 0; o < runs_.size(); ++o) {
                    const Run& out = runs_[o];
                    if (!out.alive || kind_[out.from] != Joint || find(out.from) != find(in.to) || !reach.count(out.from)) continue;
                    if (in.legs.back().chain == out.legs.front().chain) continue;  // straight back where it came from
                    const Vec2 b = (out.pts[1] - out.pts[0]).unit();
                    const double turn = std::abs(std::atan2(a.cross(b), a.dot(b)));
                    (turn < 2.45 ? moves_[i] : back).push_back(static_cast<int>(o));
                }
                if (moves_[i].empty()) moves_[i] = back;
            }
            if (!prune()) break;
        }
        if (std::none_of(runs_.begin(), runs_.end(), [](const Run& r) { return r.alive; })) throw MapError("The roads in this circle do not connect into anything traffic could cross. Move the circle, or make it larger.");
    }

    static Pose pose_at(const Run& r, bool end, double d) {
        const Vec2 p = end ? r.pts.back() : r.pts.front();
        const Vec2 u = (end ? p - r.pts[r.pts.size() - 2] : r.pts[1] - p).unit();
        Pose q;
        q.p = p + u.right() * d;
        q.yaw = std::atan2(u.y, u.x);
        return q;
    }
    Curve turn_path(const Run& in, const Run& out) const {
        const double yaw = wrap_angle(pose_at(out, false, 0).yaw - pose_at(in, true, 0).yaw);
        const double side = yaw > 0.5 ? -1 : (yaw < -0.5 ? 1 : 0);  // turns run from the outermost lane into the outermost lane
        return junction_curve(pose_at(in, true, side * (in.lanes - 1) * in.lane_w / 2), pose_at(out, false, side * (out.lanes - 1) * out.lane_w / 2));
    }
    double turn_radius(const Run& in, const Run& out) const { return turn_path(in, out).min_radius(); }

    // Does this turn lead through a third street of the junction? That happens where
    // two junctions are a few metres apart, yet too wide to be one: whoever waits on
    // the link between them would stand in the way for good.
    bool crosses_street(const Run& in, const Run& out) {
        const Line way = turn_path(in, out).pts;
        const int here = find(in.to);
        for (const Run& r : runs_) {
            if (!r.alive || &r == &in || &r == &out) continue;
            const bool ends = kind_[r.to] == Joint && find(r.to) == here, starts = kind_[r.from] == Joint && find(r.from) == here;
            if (!ends && !starts) continue;
            const double len = length_of(r.pts), half = r.lanes * r.lane_w / 2 - 0.5;
            double s = 0;
            for (std::size_t i = 1; i < r.pts.size(); ++i) {
                const Vec2 d = r.pts[i] - r.pts[i - 1];
                const double l = d.norm();
                for (Vec2 p : way) {
                    const double along = (p - r.pts[i - 1]).dot(d) / std::max(1e-9, l), at = s + along;
                    if (along < 0 || along > l || std::abs(d.cross(p - r.pts[i - 1])) > half * l) continue;
                    if (std::min(starts ? at : 1e9, ends ? len - at : 1e9) > 2.0 && std::abs(r.z[i] - in.z.back()) < 2.5) return true;
                }
                s += l;
            }
        }
        return false;
    }

    // Moves the ends of streets back until the turns between them can be driven,
    // and gives up turns that never can be.
    void widen_turns() {
        for (int round = 0; round < 9; ++round) {
            std::vector<char> grow_end(runs_.size(), 0), grow_start(runs_.size(), 0);
            bool any = false;
            for (std::size_t i = 0; i < runs_.size(); ++i) {
                const Run& in = runs_[i];
                if (!in.alive || kind_[in.to] != Joint) continue;
                for (int o : moves_[i]) {
                    const Run& out = runs_[o];
                    const double want = in.rank >= 2.6 && out.rank >= 2.6 ? 7.6 : 6.0;
                    if (turn_radius(in, out) >= want) continue;
                    const auto roomy = [&](const Run& r) { return length_of(r.pts) > needed(r) + 3 + (kind_[r.from] == Portal || kind_[r.to] == Portal ? 14 : 0); };
                    if (roomy(in)) { grow_end[i] = 1; any = true; }
                    if (roomy(out)) { grow_start[o] = 1; any = true; }
                }
            }
            if (!any) break;
            std::vector<char> redo(runs_.size(), 0);
            std::map<std::pair<int, int>, bool> done;  // chain ends already moved
            for (std::size_t i = 0; i < runs_.size(); ++i) {
                Run& r = runs_[i];
                const auto move = [&](int c, int end) {
                    if (!done.emplace(std::make_pair(c, end), true).second) return;
                    trim_[c][end] += 1.5;
                    for (std::size_t k = 0; k < runs_.size(); ++k)
                        if (runs_[k].alive && std::any_of(runs_[k].legs.begin(), runs_[k].legs.end(), [&](const Leg& l) { return l.chain == c; })) redo[k] = 1;
                };
                if (grow_end[i]) move(r.legs.back().chain, 1 - r.legs.back().dir);
                if (grow_start[i]) move(r.legs.front().chain, r.legs.front().dir);
            }
            for (std::size_t k = 0; k < runs_.size(); ++k) if (redo[k]) shape(runs_[k]);
        }
        std::vector<int> feeders(runs_.size(), 0);
        for (std::size_t i = 0; i < runs_.size(); ++i) if (runs_[i].alive) for (int o : moves_[i]) ++feeders[o];
        for (std::size_t i = 0; i < runs_.size(); ++i) {
            if (!runs_[i].alive || kind_[runs_[i].to] != Joint) continue;
            auto& m = moves_[i];
            for (std::size_t k = m.size(); k-- > 0 && m.size() > 1;) {
                if (feeders[m[k]] < 2 || (turn_radius(runs_[i], runs_[m[k]]) >= 3.6 && !crosses_street(runs_[i], runs_[m[k]]))) continue;
                --feeders[m[k]];
                m.erase(m.begin() + static_cast<std::ptrdiff_t>(k));
                ++rep_.dropped_turns;
            }
        }
        while (prune())
            for (auto& m : moves_) std::erase_if(m, [&](int o) { return !runs_[o].alive; });
    }

    // A lane from which no turn starts would only trap whoever is in it.
    bool drop_useless_lanes() {
        bool any = false;
        for (std::size_t i = 0; i < runs_.size(); ++i) {
            Run& r = runs_[i];
            if (!r.alive || r.lanes < 2 || kind_[r.to] != Joint) continue;
            std::vector<int> outs;
            for (int o : moves_[i]) outs.push_back(runs_[o].edge);
            std::vector<char> used(r.lanes, 0);
            for (const Movement& m : plan_movements(n_, r.edge, outs)) for (int l = m.l0; l <= m.l1; ++l) used[l] = 1;
            const int count = static_cast<int>(std::count(used.begin(), used.end(), 1));
            if (count == r.lanes || count == 0) continue;
            r.lanes = count;
            any = true;
        }
        if (!any) return false;
        for (Run& r : runs_) if (r.alive) shape(r);
        n_.edges.clear();
        rep_.streets = 0;
        return true;
    }

    // As StreetGraph::drop_traps, now that every turn is known.
    bool prune() {
        const int n = static_cast<int>(runs_.size());
        std::vector<char> in(n, 0), out(n, 0);
        for (bool again = true; again;) {
            again = false;
            for (int i = 0; i < n; ++i) {
                const Run& r = runs_[i];
                if (!r.alive) continue;
                const auto mark = [&](std::vector<char>& f, int k) { if (!f[k]) { f[k] = 1; again = true; } };
                if (kind_[r.from] == Portal) mark(in, i);
                if (kind_[r.to] == Portal) mark(out, i);
                for (int o : moves_[i]) { if (in[i]) mark(in, o); if (out[o]) mark(out, i); }
            }
        }
        bool any = false;
        for (int i = 0; i < n; ++i)
            if (runs_[i].alive && !(in[i] && out[i])) { runs_[i].alive = false; any = true; ++rep_.dropped_oneway_traps; }
        return any;
    }

    // -------------------------------------------------------------- network ----

    void make_edges() {
        for (Run& r : runs_) {
            if (!r.alive) continue;
            r.edge = n_.add_road(r.pts, yaws_of(r.pts), r.lanes, r.lane_w, r.speed);
            Edge& e = n_.edges[r.edge];
            std::vector<double> z = r.z;
            for (int pass = 0; pass < 12; ++pass)
                for (std::size_t i = 1; i + 1 < z.size(); ++i) z[i] = (z[i - 1] + 2 * z[i] + z[i + 1]) / 4;
            std::vector<double> at(r.pts.size(), 0);
            for (std::size_t i = 1; i < at.size(); ++i) at[i] = at[i - 1] + (r.pts[i] - r.pts[i - 1]).norm();
            std::size_t j = 0;
            e.spine.set_height([&](double s) {
                while (j + 2 < at.size() && at[j + 1] < s) ++j;
                return lerp(z[j], z[j + 1], std::clamp((s - at[j]) / std::max(1e-9, at[j + 1] - at[j]), 0.0, 1.0));
            });
            e.name = r.name;
            e.rank = r.rank;
            e.ring = r.ring;
            ++rep_.streets;
        }
        for (const Run& r : runs_)
            if (r.alive && r.twin >= 0 && runs_[r.twin].alive && runs_[runs_[r.twin].twin].edge == r.edge) n_.edges[r.edge].twin = runs_[r.twin].edge;
    }

    void make_junctions() {
        std::map<int, std::vector<int>> ins;  // cluster to incoming runs
        for (int i = 0; i < static_cast<int>(runs_.size()); ++i)
            if (runs_[i].alive && kind_[runs_[i].to] != Portal) ins[find(runs_[i].to)].push_back(i);
        for (const auto& [cl, list] : ins) {
            std::vector<Vec2> mouths;
            for (int i : list) {
                mouths.push_back(runs_[i].pts.back());
                for (int o : moves_[i]) mouths.push_back(runs_[o].pts.front());
            }
            Vec2 c;
            for (Vec2 p : mouths) c = c + p * (1.0 / mouths.size());
            double radius = 4;
            for (Vec2 p : mouths) radius = std::max(radius, (p - c).norm());
            const int j = n_.add_junction(c, radius);
            cluster_of_[j] = cl;
            if (kind_[cl] == Loop) { turning_loop(j, list[0]); continue; }
            ++rep_.junctions;
            bool ring_in = false, ring_out = false;
            for (int i : list) {
                ring_in |= runs_[i].ring;
                std::vector<int> outs;
                for (int o : moves_[i]) { outs.push_back(runs_[o].edge); ring_out |= runs_[o].ring; }
                if (!along_ring(j, i)) wire_approach(n_, j, runs_[i].edge, outs);
            }
            n_.junctions[j].roundabout = ring_in && ring_out;
            // Without lights the lesser road gives way, and so does the stem of a T.
            double top = 0;
            for (int i : list) top = std::max(top, runs_[i].rank);
            const auto straight = [&](int i) {
                const auto& l = n_.edges[runs_[i].edge].links;
                return std::any_of(l.begin(), l.end(), [](const Link& k) { return k.turn == Turn::Straight; });
            };
            const bool any_straight = std::any_of(list.begin(), list.end(), straight);
            for (int i : list) n_.edges[runs_[i].edge].yields = runs_[i].rank < top - 0.8 || (any_straight && !straight(i));
        }
        for (Junction& j : n_.junctions) {
            set_priorities(n_, j.id);
            if (j.roundabout) ++rep_.roundabouts;
        }
        for (const Junction& j : n_.junctions) if (kind_[cluster_of_[j.id]] != Loop) set_stop_lines(n_, j.id);
        clear_oncoming(n_);
    }

    // Round a dead end: a little right, a wide left, a little right.
    void turning_loop(int j, int i) {
        const Run &in = runs_[i], &out = runs_[in.twin];
        const Edge& e = n_.edges[in.edge];
        const Pose a = e.spine.eval(e.length(), 0), b = n_.edges[out.edge].spine.eval(0, 0);
        const double o = (b.p - a.p).norm() / 2, alpha = std::acos(std::min(1.0, (o + kLoop) / (2 * kLoop)));
        Line p{a.p};
        std::vector<double> yaw{a.yaw};
        const auto arc = [&](double turn) {
            const int n = static_cast<int>(std::abs(turn) * kLoop / 0.1);
            for (int k = 0; k < n; ++k) {
                yaw.push_back(yaw.back() + turn / n);
                p.push_back(p.back() + heading(yaw.back() - turn / n / 2) * (std::abs(turn) * kLoop / n));
            }
        };
        arc(-alpha);
        arc(kPi + 2 * alpha);
        arc(-alpha);
        // The two carriageways may end a little apart: spread the difference.
        const Vec2 miss = b.p - p.back();
        for (std::size_t k = 0; k < p.size(); ++k) p[k] = p[k] + miss * (static_cast<double>(k) / (p.size() - 1));
        n_.connect_along(j, in.edge, 0, 0, out.edge, 0, p, yaw, Turn::Left, 3, 0);
        ++rep_.turning_loops;
    }

    // A roundabout too small to hold vehicles between its arms became one junction.
    // Its paths still go round the island.
    bool along_ring(int j, int i) {
        const Run& in = runs_[i];
        const auto reach = inside(in.to);
        const auto round = [&](int o) {
            double d = 0;
            for (const Leg& l : reach.at(runs_[o].from)) if (chain(l.chain).ring) d += chain(l.chain).len;
            return d;
        };
        if (std::none_of(moves_[i].begin(), moves_[i].end(), [&](int o) { return round(o) > 8; })) return false;
        std::vector<int> outs;
        for (int o : moves_[i]) outs.push_back(runs_[o].edge);
        const auto& ap = n_.junctions[j].approaches;
        const int k = static_cast<int>(std::find(ap.begin(), ap.end(), in.edge) - ap.begin());
        for (const Movement& m : plan_movements(n_, in.edge, outs)) {
            const int o = *std::find_if(moves_[i].begin(), moves_[i].end(), [&](int x) { return runs_[x].edge == m.out; });
            const int group = 2 * k + (m.turn == Turn::Left ? 1 : 0);
            if (round(o) <= 8) { n_.connect(j, in.edge, m.l0, m.l1, m.out, m.m0, m.turn, 1, group); continue; }
            Line way;
            for (const Leg& l : reach.at(runs_[o].from)) {
                Line p = chain(l.chain).pts;
                if (l.dir) std::reverse(p.begin(), p.end());
                way.insert(way.end(), p.begin() + (way.empty() ? 0 : 1), p.end());
            }
            const double len = length_of(way), cut = std::min(6.0, len * 0.3);
            const Edge &f = n_.edges[in.edge], &t = n_.edges[m.out];
            const int lanes = m.l1 - m.l0 + 1;
            const Pose a = f.spine.eval(f.length(), -f.width / 2 + (m.l0 + lanes / 2.0) * f.lane_width()), b = t.spine.eval(0, -t.width / 2 + (m.m0 + lanes / 2.0) * t.lane_width());
            // On the ring keep to the lane the turn starts or ends in.
            const double off = f.ring ? -f.width / 2 + (m.l0 + lanes / 2.0) * f.lane_width() : t.ring ? -t.width / 2 + (m.m0 + lanes / 2.0) * t.lane_width() : 0;
            const Line arc = rounded(way, 80);
            const auto bend = yaws_of(arc);
            Line p, q;
            double s = 0;
            for (std::size_t x = 0; x < arc.size(); ++x) {
                if (x) s += (arc[x] - arc[x - 1]).norm();
                if (s >= cut && s <= len - cut) p.push_back(arc[x] + heading(bend[x]).right() * off);
            }
            // Ease in and out of the ring; a path that stays on it simply continues.
            q = curve(a.p, heading(a.yaw), p.front(), (p[1] - p[0]).unit());
            q.insert(q.end(), p.begin() + 1, p.end());
            const Line out = curve(p.back(), (p.back() - p[p.size() - 2]).unit(), b.p, heading(b.yaw));
            q.insert(q.end(), out.begin() + 1, out.end());
            auto yaw = yaws_of(q);
            yaw.front() = a.yaw;
            yaw.back() = b.yaw;
            n_.connect_along(j, in.edge, m.l0, m.l1, m.out, m.m0, q, yaw, m.turn, 1, group);
        }
        return true;
    }

    // Controls along the last metres of a run, or among the junction's own nodes.
    template <class F> bool near_end(const Run& r, double reach, F&& test) const {
        double from_end = 0;
        for (auto l = r.legs.rbegin(); l != r.legs.rend() && from_end < reach; ++l) {
            for (const Mark& m : chain(l->chain).marks) {
                const double d = from_end + (l->dir ? m.s : chain(l->chain).len - m.s);
                if (d < reach && d < r.len / 2 + 5 && test(m)) return true;
            }
            from_end += chain(l->chain).len;
        }
        return false;
    }

    void make_signals() {
        int unlit = 0;
        for (Junction& j : n_.junctions) {
            const int cl = cluster_of_[j.id];
            if (kind_[cl] == Loop) continue;
            bool mapped = false, crossing = false;
            for (int n : members_[cl]) { mapped |= g_.nodes[n].signal; crossing |= g_.nodes[n].crossing; }
            int lanes = 0, major = 0;
            for (const Run& r : runs_) {
                if (!r.alive || kind_[r.to] == Portal || find(r.to) != cl) continue;
                mapped |= near_end(r, 48, [](const Mark& m) { return m.signal; });
                Edge& e = n_.edges[r.edge];
                e.crossing = crossing || near_end(r, trim_[r.legs.back().chain][1 - r.legs.back().dir] + 9, [](const Mark& m) { return m.crossing; });
                lanes += r.lanes;
                if (r.rank >= 3) ++major;
            }
            // No lights in the data, but too busy to work without.
            const bool busy = !j.roundabout && j.approaches.size() >= 4 && major >= 3 && lanes >= 6;
            if (!mapped && !busy) continue;
            if (j.circle >= 0 && n_.circles[j.circle].length < kLitRing) { ++unlit; continue; }
            Signal s;
            if (!plan_phases(n_, j.id, s)) continue;
            s.id = static_cast<int>(n_.signals.size());
            s.junction = j.id;
            double offset = std::fmod(std::abs(j.center.x * 0.11 + j.center.y * 0.07), 30.0);
            if (ring_through(j)) {
                // Lights on a ring work together: every entry at once, then the ring clears.
                offset = 0;
                const int g = 2 * static_cast<int>(std::find_if(j.approaches.begin(), j.approaches.end(), [&](int a) { return n_.edges[a].ring; }) - j.approaches.begin());
                for (std::size_t p = 0; p < s.phases.size(); ++p) {
                    const bool ring = s.group_in_phase(g, static_cast<int>(p));
                    s.phases[p].green = ring ? 24 : 12;
                    if (ring) s.phase = static_cast<int>(p);
                }
            }
            s.t = offset;
            while (s.t >= s.phase_length(s.phase)) { s.t -= s.phase_length(s.phase); s.phase = (s.phase + 1) % static_cast<int>(s.phases.size()); }
            n_.signals.push_back(s);
            j.signal = s.id;
            for (int a : j.approaches) {
                Edge& e = n_.edges[a];
                e.crossing = true;
                e.waiting_box = e.lanes >= 2 && e.length() > 45 && !e.ring;
            }
            set_stop_lines(n_, j.id);
            ++rep_.signals;
        }
        // On a small ring the queue at a red light reaches back over the entry before
        // it, and then nobody moves. Vehicles take turns there instead.
        if (unlit) rep_.notes.push_back("the roundabout is too small for traffic lights: vehicles take turns");
    }

    bool ring_through(const Junction& j) const {
        return std::any_of(j.connectors.begin(), j.connectors.end(), [&](int c) { return n_.edges[n_.edges[c].from].ring && n_.edges[n_.edges[c].to].ring; });
    }

    // Zebras between junctions, and bus stops at the kerb.
    void make_stops() {
        for (int c = 0; c < static_cast<int>(g_.chains.size()); ++c) {
            if (!chain(c).alive || internal_[c] || chain(c).ring) continue;
            double last = -1e9;
            for (const Mark& m : chain(c).marks) {
                if (!m.crossing || m.s - last < 60) continue;
                const Vec2 p = point_at(chain(c).pts, m.s);
                Crosswalk w;
                Vec2 u;
                double half = 0;
                for (const Run& r : runs_) {
                    if (!r.alive || std::none_of(r.legs.begin(), r.legs.end(), [&](const Leg& l) { return l.chain == c; })) continue;
                    const Edge& e = n_.edges[r.edge];
                    const Vec2 q = e.spine.project(p);
                    if (q.x < 22 || q.x > e.length() - 18) { w.stops.clear(); break; }
                    w.stops.push_back({e.id, q.x - w.width / 2 - 1.2});
                    u = heading(e.spine.eval(q.x, 0).yaw);
                    half = std::max(half, std::abs(q.y) + e.width / 2);
                }
                if (w.stops.empty()) continue;
                last = m.s;
                w.id = static_cast<int>(n_.crosswalks.size());
                w.a = p + u.right() * (half + 1.5);
                w.b = p - u.right() * (half + 1.5);
                w.period = m.crossing_signals || m.signal ? 52 : 40;
                w.walk = std::clamp(4.0 + 2 * half / 1.4, 8.0, 14.0);
                w.t = std::fmod(std::abs(p.x + p.y), w.period);
                n_.crosswalks.push_back(w);
                ++rep_.crossings;
            }
        }
        for (const MapControl& c : spec_.controls) {
            if (c.kind != MapControl::BusStop) continue;
            const Vec2 p{c.p.x, c.p.y * (spec_.left_hand ? -1 : 1)};
            int best = -1;
            double near = 9, at = 0;
            for (const Edge& e : n_.edges) {
                if (e.connector || e.lanes < 2 || e.length() < 85 || e.ring) continue;
                const Vec2 q = e.spine.project(p);
                const double off = std::abs(q.y - e.width / 2);  // stops stand at the kerb, or are mapped on the road itself
                if (q.y < -1 || off > near) continue;
                near = off;
                best = e.id;
                at = q.x;
            }
            if (best < 0) continue;
            at = std::clamp(at, 46.0, n_.edges[best].length() - 30);
            if (std::any_of(n_.bus_stops.begin(), n_.bus_stops.end(), [&](const BusStop& b) { return b.edge == best && std::abs(b.s - at) < 90; })) continue;
            n_.bus_stops.push_back({static_cast<int>(n_.bus_stops.size()), best, at, at - 30, at + 12, 0, 7});
            ++rep_.bus_stops;
        }
        n_.index_furniture();
    }

    void make_portals() {
        std::vector<const Edge*> exits;
        for (Edge& e : n_.edges) {
            e.pull = e.lanes * std::clamp(e.rank - 1.5, 0.5, 4.0);
            if (e.links.empty()) exits.push_back(&e);
        }
        rep_.exits = static_cast<int>(exits.size());
        for (const Run& r : runs_) {
            if (!r.alive || kind_[r.from] != Portal) continue;
            const Edge& e = n_.edges[r.edge];
            if (std::none_of(exits.begin(), exits.end(), [&](const Edge* x) { return x->id == e.id || (x->id != e.twin && n_.next_link(e.id, x->id) >= 0); })) continue;
            const double per_lane = e.rank >= 5.5 ? 5.5 : e.rank >= 4.4 ? 5.0 : e.rank >= 3.4 ? 4.0 : e.rank >= 2.6 ? 3.0 : e.rank >= 1.5 ? 1.2 : 0.6;
            w_.add_entrance(e.id, per_lane * e.lanes, e.rank >= 3.4 ? kArterial : (e.rank >= 2.6 ? kStreet : kLane));
            ++rep_.entries;
        }
        // Normal traffic is what the junctions inside can pass on.
        double inflow = 0;
        for (const SpawnZone& z : w_.zones()) inflow += z.rate;
        if (inflow > kMostInflow) w_.scale_entrances(kMostInflow / inflow);
        if (!rep_.entries) throw MapError("Every road in this circle leads out of it and none leads in. Move the circle a little.");
    }

    void describe() {
        sc_.info.name = spec_.name.empty() ? "Imported map" : spec_.name;
        const double r = spec_.radius;
        sc_.info.overview = {0.35 * r, -0.95 * r, 0.75 * r, 0, -0.05 * r, 0};
        // Street level views at the busiest junction near the middle.
        const Junction* best = nullptr;
        double most = -1;
        for (const Junction& j : n_.junctions) {
            double score = 0;
            for (int a : j.approaches) score += n_.edges[a].lanes * n_.edges[a].rank;
            score *= std::exp(-j.center.norm() / (0.5 * r));
            if (score > most) { most = score; best = &j; }
        }
        if (!best) {
            sc_.info.street = {20, -20, 2.2, 0, 0, 1.5};
            sc_.info.hero = {40, -46, 24, 0, 0, 0};
            return;
        }
        const Vec2 c = best->center;
        const Edge& e = n_.edges[*std::max_element(best->approaches.begin(), best->approaches.end(), [&](int a, int b) { return n_.edges[a].lanes < n_.edges[b].lanes; })];
        const Pose side = e.spine.eval(e.length() - 6, e.width / 2 + 2.5);
        sc_.info.street = {side.p.x, side.p.y, side.z + 2.2, c.x, c.y, side.z + 1.2};
        const Vec2 away = (side.p - c).unit();
        const double d = best->radius + 34;
        sc_.info.hero = {c.x + away.x * d + away.y * 14, c.y + away.y * d - away.x * 14, side.z + 26, c.x, c.y, side.z};
    }

    const MapSpec& spec_;
    StreetGraph& g_;
    Scenario& sc_;
    World& w_;
    Network& n_;
    ImportReport& rep_;
    std::vector<Kind> kind_;
    std::vector<std::array<int, 3>> fork_;  // the two-way road, the carriageway in, the carriageway out
    std::vector<int> group_;
    std::vector<std::vector<int>> members_;
    std::vector<std::array<double, 2>> trim_, cap_;  // per chain end
    std::vector<char> internal_;                     // chains swallowed by a junction
    std::vector<std::vector<double>> height_;        // per chain, every 2 m
    std::vector<Run> runs_;
    std::vector<std::vector<int>> moves_;            // per run: runs it may continue on
    std::map<int, int> cluster_of_;
};
}  // namespace

Scenario import_map(const MapSpec& spec, uint64_t seed, ImportReport* report) {
    ImportReport local;
    ImportReport& rep = report ? *report : local;
    rep = {};
    if (!(spec.radius >= 50 && spec.radius <= 2000)) throw MapError("The circle must have a radius between 50 m and 2 km.");
    Scenario sc;
    sc.world = std::make_unique<World>(seed);
    StreetGraph graph(spec, rep);
    Builder(spec, graph, sc, rep).build();
    return sc;
}

}  // namespace sim
