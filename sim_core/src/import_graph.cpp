// Step one of an import: OpenStreetMap ways become a clean graph of streets.
#include "import_graph.hpp"

#include <numeric>
#include <unordered_map>

namespace sim::import {

namespace {
constexpr double kMerge = 3.0;        // m: vertices closer than this are one
constexpr double kTolerance = 0.5;    // m: how far a simplified line may stray
constexpr double kStub = 15.0;        // m: shorter dead ends are noise
constexpr double kLoopStreet = 60.0;  // m: longer two-way dead ends get a turning loop
constexpr double kRim = 28.0;         // m: junctions this close to the edge of the map are left outside it
constexpr double kIsland = 150.0;     // m of road a separate network must have to be worth keeping
constexpr double kUTurn = 2.6;        // rad: turning further than this is going back

struct Class { const char* kind; double rank, speed; int per_side, oneway; };
constexpr Class kClasses[] = {
    {"motorway", 7, 90, 3, 3}, {"trunk", 6, 60, 2, 3}, {"primary", 5, 50, 2, 2}, {"secondary", 4, 50, 2, 2},
    {"tertiary", 3, 40, 1, 1}, {"unclassified", 2, 30, 1, 1}, {"residential", 2, 30, 1, 1}, {"living_street", 1, 15, 1, 1},
};

Attr attributes(const MapWay& w) {
    Class c = kClasses[6];
    for (const Class& k : kClasses) if (w.kind == k.kind) c = k;
    Attr a;
    a.name = w.name;
    a.kind = w.kind;
    a.rank = w.link ? c.rank - 0.5 : c.rank;
    a.speed = std::clamp(w.speed > 0 ? w.speed : c.speed * (w.link ? 0.8 : 1.0), 15.0, 100.0) / 3.6;
    if (w.oneway || w.roundabout) {
        a.fwd = w.lanes ? w.lanes : (w.fwd ? w.fwd : (w.link ? 1 : c.oneway));
        a.bwd = 0;
    } else {
        a.fwd = w.fwd ? w.fwd : (w.lanes ? (w.bwd ? w.lanes - w.bwd : (w.lanes + 1) / 2) : c.per_side);
        a.bwd = w.bwd ? w.bwd : (w.lanes ? w.lanes - a.fwd : a.fwd);
        a.bwd = std::clamp(a.bwd, 1, 4);
    }
    a.fwd = std::clamp(a.fwd, 1, 4);
    if (w.width > 0) a.lane_w = std::clamp(w.width / (a.fwd + a.bwd), 2.9, 3.8);
    return a;
}
}  // namespace

double length_of(const Line& l) {
    double d = 0;
    for (std::size_t i = 1; i < l.size(); ++i) d += (l[i] - l[i - 1]).norm();
    return d;
}

Vec2 point_at(const Line& l, double s) {
    for (std::size_t i = 1; i < l.size(); ++i) {
        const double d = (l[i] - l[i - 1]).norm();
        if (s <= d && d > 0) return l[i - 1] + (l[i] - l[i - 1]) * (std::max(0.0, s) / d);
        s -= d;
    }
    return l.back();
}

// Ramer-Douglas-Peucker.
Line simplify(const Line& l, double tolerance) {
    if (l.size() < 3) return l;
    const Vec2 a = l.front(), ab = l.back() - a;
    std::size_t far = 0;
    double worst = tolerance;
    for (std::size_t i = 1; i + 1 < l.size(); ++i) {
        const Vec2 q = l[i] - a;
        const double t = std::clamp(q.dot(ab) / std::max(1e-9, ab.dot(ab)), 0.0, 1.0);
        const double d = (q - ab * t).norm();
        if (d > worst) { worst = d; far = i; }
    }
    if (!far) return {l.front(), l.back()};
    const auto cut = l.begin() + static_cast<std::ptrdiff_t>(far);
    Line left = simplify(Line(l.begin(), cut + 1), tolerance);
    const Line right = simplify(Line(cut, l.end()), tolerance);
    left.insert(left.end(), right.begin() + 1, right.end());
    return left;
}

StreetGraph::StreetGraph(const MapSpec& spec, ImportReport& report) : radius_(spec.radius), rep_(report) {
    read(spec);
    if (chains.empty()) throw MapError("There are no roads for cars inside this circle.");
    contract_short();
    join_all();
    cut_rim();
    drop_twins();
    join_all();
    while (drop_stubs()) join_all();
    drop_islands();
    for (int k = 0; k < 20; ++k) {
        const bool traps = drop_traps(), stubs = drop_stubs();
        join_all();
        if (!traps && !stubs) break;
    }
    if (std::none_of(chains.begin(), chains.end(), [](const Chain& c) { return c.alive; }))
        throw MapError("No road leads through this circle: traffic could not enter and leave it. Move the circle onto a through road, or make it larger.");
    finish_shapes();
}

int StreetGraph::add_node(Vec2 p) {
    nodes.push_back({});
    nodes.back().p = p;
    return static_cast<int>(nodes.size()) - 1;
}

void StreetGraph::add_chain(int a, int b, const Attr& at, bool ring, int level) {
    Chain c;
    c.a = a;
    c.b = b;
    c.pts = {nodes[a].p, nodes[b].p};
    c.at = at;
    c.ring = ring;
    c.len = length_of(c.pts);
    c.parts = {{at, c.len}};
    c.spans = {{0, c.len, level}};
    const int id = static_cast<int>(chains.size());
    chains.push_back(std::move(c));
    nodes[a].ends.push_back(id);
    nodes[b].ends.push_back(id);
}

void StreetGraph::detach(int c) {
    for (int n : {chains[c].a, chains[c].b}) {
        auto& e = nodes[n].ends;
        e.erase(std::remove(e.begin(), e.end(), c), e.end());
    }
    chains[c].alive = false;
}

void StreetGraph::reverse(Chain& c) {
    std::swap(c.a, c.b);
    std::reverse(c.pts.begin(), c.pts.end());
    std::swap(c.at.fwd, c.at.bwd);
    for (auto& p : c.parts) std::swap(p.first.fwd, p.first.bwd);
    for (Mark& m : c.marks) m.s = c.len - m.s;
    for (Span& s : c.spans) s = {c.len - s.s1, c.len - s.s0, s.level};
    std::reverse(c.marks.begin(), c.marks.end());
    std::reverse(c.spans.begin(), c.spans.end());
}

void StreetGraph::read(const MapSpec& spec) {
    const double flip = spec.left_hand ? -1.0 : 1.0;
    std::unordered_map<int64_t, int> index;
    for (const MapWay& w : spec.ways) {
        if (w.pts.size() < 2 || w.nodes.size() != w.pts.size()) continue;
        ++rep_.ways;
        const Attr at = attributes(w);
        const auto node = [&](std::size_t i) {
            const auto [it, fresh] = index.try_emplace(w.nodes[i], static_cast<int>(nodes.size()));
            if (fresh) add_node({w.pts[i].x, w.pts[i].y * flip});
            return it->second;
        };
        for (std::size_t i = 0; i + 1 < w.pts.size(); ++i) {
            const Vec2 p{w.pts[i].x, w.pts[i].y * flip}, d = Vec2{w.pts[i + 1].x, w.pts[i + 1].y * flip} - p;
            // The part of this segment inside the circle, as fractions of it.
            const double A = d.dot(d), B = p.dot(d), C = p.dot(p) - radius_ * radius_, disc = B * B - A * C;
            if (A < 1e-9 || disc <= 0) continue;
            const double t0 = (-B - std::sqrt(disc)) / A, t1 = (-B + std::sqrt(disc)) / A;
            if (t1 <= 0 || t0 >= 1) continue;
            const auto portal = [&](double t) { const int n = add_node(p + d * t); nodes[n].portal = true; return n; };
            const int a = t0 > 0 ? portal(t0) : node(i), b = t1 < 1 ? portal(t1) : node(i + 1);
            if (a != b) add_chain(a, b, at, w.roundabout, w.level);
        }
    }
    for (const MapControl& c : spec.controls) {
        const auto it = index.find(c.node);
        if (it == index.end()) continue;
        Node& n = nodes[it->second];
        if (c.kind == MapControl::Signals) n.signal = true;
        if (c.kind == MapControl::Crossing) { n.crossing = true; n.crossing_signals |= c.signals; }
    }
}

// Nodes closer than 3 m become one. A roundabout keeps its shape.
void StreetGraph::contract_short() {
    for (bool again = true; again;) {
        again = false;
        for (int c = 0; c < static_cast<int>(chains.size()); ++c) {
            Chain& k = chains[c];
            if (!k.alive || k.len >= kMerge || k.ring) continue;
            const int a = k.a, b = k.b;
            if (nodes[a].portal && nodes[b].portal) { detach(c); continue; }
            detach(c);
            again = true;
            if (a == b) continue;
            const bool keep_a = nodes[a].portal || (!nodes[b].portal && degree(a) >= degree(b));
            const int keep = keep_a ? a : b, gone = keep_a ? b : a;
            Node& n = nodes[keep];
            const Node& g = nodes[gone];
            n.signal |= g.signal;
            n.crossing |= g.crossing;
            n.crossing_signals |= g.crossing_signals;
            for (int e : std::vector<int>(g.ends)) {
                Chain& o = chains[e];
                if (o.a == gone) { o.a = keep; o.pts.front() = n.p; }
                if (o.b == gone) { o.b = keep; o.pts.back() = n.p; }
                const double was = std::max(o.len, 1e-9);
                o.len = length_of(o.pts);
                for (Span& s : o.spans) { s.s0 *= o.len / was; s.s1 *= o.len / was; }
                for (auto& p : o.parts) p.second = o.len;
            }
            n.ends.insert(n.ends.end(), g.ends.begin(), g.ends.end());
            nodes[gone].ends.clear();
            std::sort(n.ends.begin(), n.ends.end());
            for (int e : std::vector<int>(n.ends)) if (chains[e].alive && chains[e].a == chains[e].b && chains[e].len < 2 * kMerge) detach(e);
            ++rep_.merged_points;
        }
    }
}

// Two chains that meet where nothing else does are one street.
bool StreetGraph::join_at(int n) {
    Node& m = nodes[n];
    if (m.portal || m.ends.size() != 2 || m.ends[0] == m.ends[1]) return false;
    const int i = m.ends[0], j = m.ends[1];
    if (chains[i].ring != chains[j].ring || chains[i].oneway() != chains[j].oneway()) return false;
    if (chains[i].other(n) == chains[j].other(n)) return false;  // would close on itself
    if (chains[i].oneway() && (chains[i].b == n) == (chains[j].b == n)) return false;  // both arrive, or both leave
    if (chains[i].oneway() ? chains[i].a == n : false) {
        // keep the driving direction: the arriving chain comes first
        std::swap(m.ends[0], m.ends[1]);
        return join_at(n);
    }
    Chain& x = chains[i];
    Chain& y = chains[j];
    if (x.b != n) reverse(x);
    if (y.a != n) reverse(y);
    if (m.signal || m.crossing) x.marks.push_back({x.len, m.signal, m.crossing, m.crossing_signals});
    for (Mark k : y.marks) { k.s += x.len; x.marks.push_back(k); }
    for (Span s : y.spans) {
        if (x.spans.back().level == s.level) x.spans.back().s1 = s.s1 + x.len;
        else x.spans.push_back({s.s0 + x.len, s.s1 + x.len, s.level});
    }
    x.pts.insert(x.pts.end(), y.pts.begin() + 1, y.pts.end());
    x.parts.insert(x.parts.end(), y.parts.begin(), y.parts.end());
    x.len += y.len;
    x.b = y.b;
    y.alive = false;
    m.ends.clear();
    auto& e = nodes[x.b].ends;
    std::replace(e.begin(), e.end(), j, i);
    return true;
}

void StreetGraph::join_all() {
    for (int n = 0; n < static_cast<int>(nodes.size()); ++n) join_at(n);
    // The longest part speaks for the street.
    for (Chain& c : chains) {
        if (!c.alive || c.parts.size() < 2) continue;
        std::vector<std::pair<Attr, double>> sum;
        for (const auto& p : c.parts) {
            const auto it = std::find_if(sum.begin(), sum.end(), [&](const auto& q) {
                return q.first.fwd == p.first.fwd && q.first.bwd == p.first.bwd && q.first.name == p.first.name && q.first.rank == p.first.rank;
            });
            if (it == sum.end()) sum.push_back(p); else it->second += p.second;
        }
        c.parts = sum;
        c.at = std::max_element(sum.begin(), sum.end(), [](const auto& p, const auto& q) { return p.second < q.second; })->first;
        for (const auto& p : sum) c.at.rank = std::max(c.at.rank, p.first.rank);
    }
}

// The same stretch mapped twice.
void StreetGraph::drop_twins() {
    for (std::size_t i = 0; i < chains.size(); ++i)
        for (std::size_t j = i + 1; j < chains.size() && chains[i].alive; ++j) {
            const Chain &x = chains[i], &y = chains[j];
            if (!y.alive || !((x.a == y.a && x.b == y.b) || (x.a == y.b && x.b == y.a))) continue;
            if (std::abs(x.len - y.len) > 2 || (point_at(x.pts, x.len / 2) - point_at(y.pts, y.len / 2)).norm() > 2) continue;
            detach(static_cast<int>(x.at.rank < y.at.rank ? i : j));
        }
}

// A junction right at the edge would leave stumps of road too short to enter by.
// Its streets end where they meet it instead.
void StreetGraph::cut_rim() {
    const int count = static_cast<int>(nodes.size());
    for (int n = 0; n < count; ++n) {
        if (nodes[n].portal || !nodes[n].alive() || nodes[n].p.norm() < radius_ - kRim) continue;
        const auto ends = nodes[n].ends;
        if (ends.size() < 2) continue;
        nodes[n].ends.clear();
        for (int c : ends) {
            const int p = add_node(nodes[n].p);
            nodes[p].portal = true;
            nodes[p].ends.push_back(c);
            (chains[c].a == n ? chains[c].a : chains[c].b) = p;
        }
    }
    for (int c = 0; c < static_cast<int>(chains.size()); ++c) {
        const Chain& k = chains[c];
        if (!k.alive || !nodes[k.a].portal || !nodes[k.b].portal) continue;
        if (k.len < kIsland || point_at(k.pts, k.len / 2).norm() > radius_ - kRim) detach(c);
    }
}

bool StreetGraph::drop_stubs() {
    bool any = false;
    for (int n = 0; n < static_cast<int>(nodes.size()); ++n) {
        if (nodes[n].portal || nodes[n].ends.size() != 1) continue;
        const int c = nodes[n].ends[0];
        const Chain& k = chains[c];
        if (!k.oneway() && k.len >= kLoopStreet && k.at.rank >= 2 && degree(k.other(n)) > 1) continue;
        if (k.len < kStub) ++rep_.dropped_stubs;
        else ++rep_.dropped_oneway_traps;
        detach(c);
        any = true;
    }
    return any;
}

Vec2 StreetGraph::leaving(int c, int end, double reach) const {
    const Chain& k = chains[c];
    const double r = std::min(reach, k.len * 0.6);
    return end == 0 ? (point_at(k.pts, r) - k.pts.front()).unit() : (point_at(k.pts, k.len - r) - k.pts.back()).unit();
}

// Removes every direction of travel that cannot be reached from an entrance, or
// from which there is no way out.
bool StreetGraph::drop_traps() {
    const int n = static_cast<int>(chains.size()) * 2;  // 2c: a to b, 2c + 1: b to a
    const auto exists = [&](int s) { return chains[s / 2].alive && (s % 2 == 0 || !chains[s / 2].oneway()); };
    std::vector<std::vector<int>> next(n), prev(n);
    std::vector<char> in(n, 0), out(n, 0);
    std::vector<int> todo_in, todo_out;
    for (int s = 0; s < n; ++s) {
        if (!exists(s)) continue;
        const Chain& c = chains[s / 2];
        const int from = s % 2 ? c.b : c.a, to = s % 2 ? c.a : c.b;
        if (nodes[from].portal) { in[s] = 1; todo_in.push_back(s); }
        if (nodes[to].portal) { out[s] = 1; todo_out.push_back(s); }
        const Vec2 going = leaving(s / 2, s % 2 ? 0 : 1) * -1.0;
        const auto& ends = nodes[to].ends;
        for (int k : ends) {
            for (int e : {0, 1}) {
                const int t = 2 * k + e;
                if ((e ? chains[k].b : chains[k].a) != to || !exists(t)) continue;
                if (k == s / 2 && !(ends.size() == 1 && !nodes[to].portal)) continue;  // back only at a turning loop
                if (k != s / 2 && std::abs(std::atan2(going.cross(leaving(k, e)), going.dot(leaving(k, e)))) > kUTurn && ends.size() > 2) continue;
                next[s].push_back(t);
                prev[t].push_back(s);
            }
        }
    }
    const auto flood = [](std::vector<int>& todo, std::vector<char>& seen, const std::vector<std::vector<int>>& step) {
        while (!todo.empty()) {
            const int s = todo.back();
            todo.pop_back();
            for (int t : step[s]) if (!seen[t]) { seen[t] = 1; todo.push_back(t); }
        }
    };
    flood(todo_in, in, next);
    flood(todo_out, out, prev);
    bool any = false;
    for (int c = 0; c < static_cast<int>(chains.size()); ++c) {
        if (!chains[c].alive) continue;
        const bool ab = in[2 * c] && out[2 * c], ba = exists(2 * c + 1) && in[2 * c + 1] && out[2 * c + 1];
        if (ab && (ba || chains[c].oneway())) continue;
        any = true;
        ++rep_.dropped_oneway_traps;
        if (!ab && !ba) { detach(c); continue; }
        if (!ab) reverse(chains[c]);
        chains[c].at.bwd = 0;
        for (auto& p : chains[c].parts) p.first.bwd = 0;
    }
    return any;
}

// Networks that touch nothing else stay only if traffic can cross them.
void StreetGraph::drop_islands() {
    std::vector<int> group(nodes.size());
    std::iota(group.begin(), group.end(), 0);
    const auto find = [&](int n) { while (group[n] != n) n = group[n] = group[group[n]]; return n; };
    for (const Chain& c : chains) if (c.alive) group[find(c.a)] = find(c.b);
    struct Island { double len = 0; bool in = false, out = false; };
    std::map<int, Island> all;
    for (const Chain& c : chains) {
        if (!c.alive) continue;
        Island& i = all[find(c.a)];
        i.len += c.len;
        i.in |= nodes[c.a].portal || (nodes[c.b].portal && !c.oneway());
        i.out |= nodes[c.b].portal || (nodes[c.a].portal && !c.oneway());
    }
    double most = 0;
    for (const auto& [n, i] : all) if (i.in && i.out) most = std::max(most, i.len);
    for (int c = 0; c < static_cast<int>(chains.size()); ++c) {
        if (!chains[c].alive) continue;
        const Island& i = all[find(chains[c].a)];
        if (i.in && i.out && (i.len >= kIsland || i.len == most)) continue;
        detach(c);
        ++rep_.dropped_islands;
    }
}

// Final shapes: simplified lines, and a node at every sharp corner so that it is
// driven like a junction with two arms.
void StreetGraph::finish_shapes() {
    const auto turn_at = [](const Line& l, std::size_t i) {
        const Vec2 a = l[i] - l[i - 1], b = l[i + 1] - l[i];
        return std::atan2(a.cross(b), a.dot(b));
    };
    for (std::size_t ci = 0; ci < chains.size(); ++ci) {  // grows while we split
        if (!chains[ci].alive) continue;
        Line l = simplify(chains[ci].pts, kTolerance);
        if (!chains[ci].ring) {
            // A corner drawn with several short strokes is still one corner.
            for (std::size_t i = 1; i + 2 < l.size();) {
                const double t0 = turn_at(l, i), t1 = turn_at(l, i + 1);
                const Vec2 u = (l[i] - l[i - 1]).unit(), w = (l[i + 2] - l[i + 1]).unit();
                const double cr = u.cross(w);
                if ((l[i + 1] - l[i]).norm() < 7 && t0 * t1 > 0 && std::abs(t0 + t1) > 0.9 && std::abs(cr) > 0.2) {
                    const Vec2 x = l[i] + u * ((l[i + 1] - l[i]).cross(w) / cr);
                    if ((x - l[i]).norm() < 9 && (x - l[i + 1]).norm() < 9) {
                        l[i] = x;
                        l.erase(l.begin() + static_cast<std::ptrdiff_t>(i) + 1);
                        continue;
                    }
                }
                ++i;
            }
        }
        const double was = chains[ci].len, now = length_of(l), k = now / was;
        chains[ci].pts = l;
        chains[ci].len = now;
        for (Mark& m : chains[ci].marks) m.s *= k;
        for (Span& s : chains[ci].spans) { s.s0 *= k; s.s1 *= k; }
        if (chains[ci].ring) continue;
        double at = 0;
        for (std::size_t i = 1; i + 1 < l.size(); ++i) {
            at += (l[i] - l[i - 1]).norm();
            if (std::abs(turn_at(l, i)) < 0.95 || at < 14 || now - at < 14) continue;
            const int n = add_node(l[i]), id = static_cast<int>(chains.size());
            Chain rest = chains[ci];
            Chain& head = chains[ci];
            rest.pts.assign(l.begin() + static_cast<std::ptrdiff_t>(i), l.end());
            rest.a = n;
            rest.len = length_of(rest.pts);
            head.pts.resize(i + 1);
            head.b = n;
            head.len = at;
            std::erase_if(head.marks, [&](const Mark& m) { return m.s > at; });
            std::erase_if(rest.marks, [&](const Mark& m) { return m.s <= at; });
            for (Mark& m : rest.marks) m.s -= at;
            std::erase_if(head.spans, [&](const Span& s) { return s.s0 >= at; });
            head.spans.back().s1 = at;
            std::erase_if(rest.spans, [&](const Span& s) { return s.s1 <= at; });
            for (Span& s : rest.spans) { s.s0 = std::max(0.0, s.s0 - at); s.s1 -= at; }
            auto& e = nodes[rest.b].ends;
            *std::find(e.begin(), e.end(), static_cast<int>(ci)) = id;
            nodes[n].ends = {static_cast<int>(ci), id};
            chains.push_back(std::move(rest));
            break;  // the rest is visited later, as a chain of its own
        }
    }
}

}  // namespace sim::import
