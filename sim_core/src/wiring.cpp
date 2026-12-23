#include "sim_core/wiring.hpp"

namespace sim {

namespace {
constexpr double kStraight = 0.75;  // rad: up to here a path counts as straight on

double end_yaw(const Edge& e) { return e.spine.eval(e.length(), 0).yaw; }
double start_yaw(const Edge& e) { return e.spine.eval(0, 0).yaw; }
}  // namespace

std::vector<Movement> plan_movements(const Network& n, int in, const std::vector<int>& outs) {
    const Edge& from = n.edges[in];
    const int lanes = from.lanes;
    const Vec2 at = from.spine.eval(from.length(), 0).p;
    const double yaw = end_yaw(from);
    std::vector<Movement> moves;
    for (int o : outs) {
        const Edge& to = n.edges[o];
        // Mostly the change of heading, but across a wide junction also where the
        // arm lies: a parallel carriageway far to the left is a left turn.
        const Vec2 off = to.spine.eval(0, 0).p - at;
        const double turn = wrap_angle(start_yaw(to) - yaw);
        const double bearing = off.norm() > 1 ? wrap_angle(std::atan2(off.y, off.x) - yaw) : 0;
        moves.push_back({o, Turn::Straight, 0, 0, 0, std::abs(turn) > 2.6 ? turn : 0.8 * turn + 0.2 * std::clamp(bearing, -1.5, 1.5)});
    }
    // From the rightmost to the leftmost.
    std::sort(moves.begin(), moves.end(), [](const Movement& a, const Movement& b) { return a.angle != b.angle ? a.angle < b.angle : a.out < b.out; });
    // One arm continues the road: the straightest, with a bonus for the same name or a ring.
    int through = -1;
    double best = kStraight;
    for (std::size_t k = 0; k < moves.size(); ++k) {
        const Edge& to = n.edges[moves[k].out];
        double score = std::abs(moves[k].angle);
        if (from.ring && to.ring) score = 0;
        else if (!from.name.empty() && from.name == to.name) score -= 0.35;
        else if (to.rank < from.rank - 1) score += 0.2;
        if (score < best) { best = score; through = static_cast<int>(k); }
    }
    const int count = static_cast<int>(moves.size());
    const int rights = through >= 0 ? through : static_cast<int>(std::count_if(moves.begin(), moves.end(), [](const Movement& m) { return m.angle < 0; }));
    const int lefts = through >= 0 ? count - through - 1 : count - rights;
    for (int k = 0; k < count; ++k) {
        Movement& m = moves[k];
        const Edge& to = n.edges[m.out];
        int use, first;
        if (k == through) {
            m.turn = Turn::Straight;
            const int keep = lanes >= 3 && lefts ? 1 : 0;  // a wide approach keeps a lane for turning left
            use = std::min(lanes - keep, to.lanes);
            first = lanes - use;
            m.m0 = to.lanes - use;
        } else if (k < rights) {
            m.turn = m.angle > -0.35 && !to.ring && !from.ring ? Turn::Straight : Turn::Right;
            // The outer two lanes of a ring may leave it, where the street has room for both.
            const bool leaves = from.ring && !to.ring;
            const int mine = through >= 0 ? (lanes >= (leaves ? 3 : 4) && to.lanes >= 2 ? 2 : 1) : (lefts ? std::max(1, lanes / 2) : lanes);
            use = std::min(mine, to.lanes);
            first = lanes - use;
            m.m0 = to.lanes - use;
        } else {
            m.turn = m.angle < 0.35 ? Turn::Straight : Turn::Left;
            const int mine = through >= 0 ? 1 : (rights ? std::max(1, lanes - lanes / 2) : lanes);
            use = std::min(mine, to.lanes);
            first = 0;
            m.m0 = 0;
        }
        if (from.ring && !to.ring) m.turn = Turn::Exit;
        if (!from.ring && to.ring) {  // joining a ring: into its outer lanes
            m.turn = Turn::Merge;
            m.m0 = to.lanes - use;
        }
        m.l0 = first;
        m.l1 = first + use - 1;
        // Over to a road that runs alongside: into the lanes that are nearest, not
        // across all of them to the far edge.
        if (k != through && m.turn == Turn::Straight && std::abs(wrap_angle(start_yaw(to) - yaw)) < 0.35) {
            const double mid = (from.lane_center(m.l0) + from.lane_center(m.l1)) / 2;
            double least = 1e9;
            for (int l = 0; l + use <= to.lanes; ++l) {
                const Vec2 land = to.spine.eval(0, (to.lane_center(l) + to.lane_center(l + use - 1)) / 2).p - at;
                const double aside = std::abs(land.dot(heading(yaw).right()) - mid);
                if (aside < least - 0.01) { least = aside; m.m0 = l; }
            }
        }
    }
    return moves;
}

std::vector<int> wire_approach(Network& n, int j, int in, const std::vector<int>& outs) {
    // An approach owns two signal groups: 2k for straight and right, 2k + 1 for left.
    const auto& ap = n.junctions[j].approaches;
    const auto it = std::find(ap.begin(), ap.end(), in);
    const int k = static_cast<int>(it - ap.begin());
    std::vector<int> all = outs, made;
    for (const Link& l : n.edges[in].links)
        if (n.edges[l.to].connector && std::find(all.begin(), all.end(), n.edges[l.to].to) == all.end()) all.push_back(n.edges[l.to].to);
    for (const Movement& m : plan_movements(n, in, all)) {
        const auto& links = n.edges[in].links;
        if (std::any_of(links.begin(), links.end(), [&](const Link& l) { return n.edges[l.to].to == m.out; })) continue;
        made.push_back(n.connect(j, in, m.l0, m.l1, m.out, m.m0, m.turn, 1, 2 * k + (m.turn == Turn::Left ? 1 : 0)));
    }
    return made;
}

void set_priorities(Network& n, int j) {
    const Junction& jn = n.junctions[j];
    const bool ranked = std::any_of(jn.approaches.begin(), jn.approaches.end(), [&](int a) { return n.edges[a].yields; }) &&
                        !std::all_of(jn.approaches.begin(), jn.approaches.end(), [&](int a) { return n.edges[a].yields; });
    for (int id : jn.connectors) {
        Edge& c = n.edges[id];
        const bool minor = n.edges[c.from].yields;
        const int kind = c.turn == Turn::Left ? 0 : (c.turn == Turn::Right ? 1 : 2);
        if (jn.roundabout) c.priority = n.edges[c.from].ring ? 5 : 1;
        else if (!ranked) c.priority = 1 + kind;
        else c.priority = minor ? (kind ? 2 : 1) : 3 + kind;
    }
}

void set_stop_lines(Network& n, int j) {
    const Junction& jn = n.junctions[j];
    struct Slice { Obb box; int from; };
    std::vector<Slice> swept;
    for (int id : jn.connectors) {
        const Edge& c = n.edges[id];
        for (double s = 0.5; s < c.length(); s += 1.0) {
            const Pose p = c.spine.eval(s, 0);
            // In a bend the body of a long vehicle covers more than its lane.
            // It is still straightening up some way after the bend has ended.
            double bend = 0;
            for (double q = -8; q <= 2; q += 2) bend = std::max(bend, std::abs(c.spine.curvature(s + q)));
            const double swing = std::min(1.1, 7 * bend);
            swept.push_back({{p.p, heading(p.yaw), 0.5, c.width / 2 + 0.1 + swing, 0}, c.from});
        }
    }
    for (int a : jn.approaches) {
        Edge& e = n.edges[a];
        const double least = std::max(e.length() * 0.45, e.length() - 24);
        double line = e.length() - 0.5;
        for (double s = e.length(); s > least; s -= 0.5) {
            const Pose p = e.spine.eval(s, 0);
            const Obb slice{p.p, heading(p.yaw), 0.25, e.width / 2 - 0.3, 0};
            if (std::any_of(swept.begin(), swept.end(), [&](const Slice& k) { return k.from != a && obb_sat(k.box, slice).overlap; })) line = std::min(line, s - 0.6);
        }
        line = std::max(line, least);
        e.stop_line_bike = line;
        e.stop_line = std::max(least - 0.5, line - (e.waiting_box ? 4.7 : 0.5));
    }
}

void clear_oncoming(Network& n) {
    constexpr double kGraze = 0.6;   // m; more than this is a crossing, and somebody has to wait
    constexpr double kTaper = 0.06;  // m to the side for every metre along
    for (Edge& c : n.edges) {
        if (!c.connector || n.edges[c.from].ring || n.edges[c.to].ring) continue;
        const int steps = std::max(1, static_cast<int>(c.length()));
        const double reach = c.length() / 2 + c.width;
        const Vec2 middle = c.spine.eval(c.length() / 2, 0).p;
        std::vector<double> cut[2] = {std::vector<double>(steps + 1, 0.0), std::vector<double>(steps + 1, 0.0)};  // left, right
        for (const Edge& o : n.edges) {
            const bool path = o.connector;
            if (o.id == c.id || o.id == c.from || o.id == c.to || o.ring || (path && (o.junction != c.junction || o.from == c.from || o.to == c.to))) continue;
            if ((o.spine.eval(o.length() / 2, 0).p - middle).norm() > reach + o.length() / 2 + o.width) continue;
            std::vector<double> found[2] = {std::vector<double>(steps + 1, 0.0), std::vector<double>(steps + 1, 0.0)};
            bool grazes = true;
            for (int k = 0; k <= steps && grazes; ++k) {
                const Pose p = c.spine.eval(c.length() * k / steps, 0);
                const Pose q = o.spine.eval(o.spine.project(p.p).x, 0);
                const Vec2 d = q.p - p.p;
                const double over = (c.width + o.width) / 2 - d.norm();
                if (over <= 0 || std::abs(d.dot(heading(q.yaw))) > 0.5 || std::abs(p.z - q.z) > 2) continue;
                grazes = over <= kGraze && heading(p.yaw).dot(heading(q.yaw)) < -0.94;
                // A street keeps its width; two paths share the loss.
                found[d.dot(heading(p.yaw).right()) > 0][k] = path ? over / 2 : over;
            }
            if (grazes) for (int side : {0, 1}) for (int k = 0; k <= steps; ++k) cut[side][k] = std::max(cut[side][k], found[side][k]);
        }
        const double step = c.length() / steps;
        double most = 0;
        for (auto& side : cut) {
            for (int k = 1; k <= steps; ++k) side[k] = std::max(side[k], side[k - 1] - kTaper * step);
            for (int k = steps; k-- > 0;) side[k] = std::max(side[k], side[k + 1] - kTaper * step);
            most += *std::max_element(side.begin(), side.end());
        }
        if (most < 0.02 || c.width - most < 2.6 * c.lanes) continue;
        c.limits.clear();
        for (int k = 0; k <= steps; ++k) c.limits.push_back({step * k, -c.width / 2 + cut[0][k], c.width / 2 - cut[1][k]});
    }
}

bool plan_phases(const Network& n, int j, Signal& s) {
    const Junction& jn = n.junctions[j];
    const int count = static_cast<int>(jn.approaches.size());
    // Paths of an approach that somebody can drive on at the moment.
    const auto paths = [&](int k) {
        std::vector<int> p;
        if (n.edges[jn.approaches[k]].flow == Flow::Shut) return p;
        for (int c : jn.connectors) if (n.edges[c].from == jn.approaches[k] && n.enterable(c)) p.push_back(c);
        return p;
    };
    const auto facing = [&](int a, int b) {
        return std::abs(wrap_angle(end_yaw(n.edges[jn.approaches[a]]) - end_yaw(n.edges[jn.approaches[b]]))) > 2.2;
    };
    const auto clash = [&](int a, int b) {
        const bool opposite = facing(a, b);
        for (int x : paths(a))
            for (const Conflict& k : n.edges[x].conflicts) {
                const Edge& o = n.edges[k.other];
                if (o.from != jn.approaches[b] || n.edges[o.from].flow == Flow::Shut || !n.enterable(o.id)) continue;
                // Facing traffic turns left through gaps, as it does everywhere.
                if (opposite && (n.edges[x].turn == Turn::Left) != (o.turn == Turn::Left)) continue;
                return true;
            }
        return false;
    };
    std::vector<int> order(count);
    for (int k = 0; k < count; ++k) order[k] = k;
    const auto weight = [&](int k) { const Edge& e = n.edges[jn.approaches[k]]; return e.rank * 4 + e.lanes; };
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return weight(a) > weight(b); });
    s.phases.clear();
    std::vector<bool> served(count, false);
    for (int k = 0; k < count; ++k) served[k] = paths(k).empty();  // nobody comes from there
    int greens = 0;
    for (int a : order) {
        if (served[a]) continue;
        std::vector<int> together;
        for (int b : order)
            if (!served[b] && std::none_of(together.begin(), together.end(), [&](int c) { return clash(b, c); })) { together.push_back(b); served[b] = true; }
        SignalPhase main, left;
        double w = 0;
        for (int k : together) {
            const Edge& e = n.edges[jn.approaches[k]];
            main.groups.push_back(2 * k);
            main.groups.push_back(2 * k + 1);
            w = std::max(w, e.rank + e.lanes);
            const auto p = paths(k);
            const bool turns = std::any_of(p.begin(), p.end(), [&](int c) { return n.edges[c].turn == Turn::Left; });
            if (turns && e.lanes >= 3 && together.size() > 1) left.groups.push_back(2 * k + 1);
        }
        main.green = std::clamp(5.0 + 2.2 * w, 9.0, 24.0);
        s.phases.push_back(main);
        ++greens;
        if (!left.groups.empty()) { left.green = 6; s.phases.push_back(left); }
    }
    s.groups = 2 * count;
    // Nobody waits longer than a minute and a half for a turn.
    double cycle = 0;
    for (const SignalPhase& p : s.phases) cycle += p.green;
    if (cycle > 62) for (SignalPhase& p : s.phases) p.green = std::max(6.0, p.green * 62 / cycle);
    return greens > 1;
}

}  // namespace sim
