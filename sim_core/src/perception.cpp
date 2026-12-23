// What a vehicle sees along the path it intends to drive, and how hard it
// brakes for it.
#include "sim_core/world.hpp"

namespace sim {

namespace {
constexpr int kLongestQueue = 200;  // vehicles
constexpr double kCrowd = 0.6;      // share of the usual time gap that will do at walking pace on a roundabout

// Smallest coordinate along `u` of the part of a box inside the rectangle
// [0, len] x [-half, half] of the frame (o, u). Returns 1e9 when they miss.
double clip_min_along(const Obb& b, Vec2 o, Vec2 u, double len, double half) {
    const Vec2 r = u.right();
    Vec2 poly[10], next[10];
    int n = 4;
    const auto c = b.corners();
    for (int i = 0; i < 4; ++i) poly[i] = {(c[i] - o).dot(u), (c[i] - o).dot(r)};
    const auto cut = [&](double nx, double ny, double lim) {  // keep nx*x + ny*y <= lim
        int m = 0;
        for (int i = 0; i < n; ++i) {
            const Vec2 p = poly[i], q = poly[(i + 1) % n];
            const double a = nx * p.x + ny * p.y - lim, b2 = nx * q.x + ny * q.y - lim;
            if (a <= 0) next[m++] = p;
            if ((a < 0 && b2 > 0) || (a > 0 && b2 < 0)) next[m++] = p + (q - p) * (a / (a - b2));
        }
        n = m;
        for (int i = 0; i < n; ++i) poly[i] = next[i];
    };
    cut(0, 1, half);
    if (n) cut(0, -1, half);
    if (n) cut(1, 0, len);
    if (n) cut(-1, 0, 0);
    double best = 1e9;
    for (int i = 0; i < n; ++i) best = std::min(best, poly[i].x);
    return best;
}
}  // namespace

double World::headway(const Vehicle& v) const {
    // In the slow crowd on a roundabout people close up.
    const Edge& e = net.edges[v.edge];
    const bool crowd = e.circle >= 0 || (e.connector && net.junctions[e.junction].circle >= 0);
    const double close = crowd ? lerp(kCrowd, 1.0, std::clamp((v.v - 5) / 5, 0.0, 1.0)) : 1.0;
    return close * v.spec->headway * (1.45 - 0.9 * settings.aggressiveness) * (1.15 - 0.3 * v.boldness) * (settings.rain ? 1.4 : 1.0);
}

double World::cruise_speed(const Vehicle& v) const {
    const Edge& e = net.edges[v.edge];
    double f = v.speed_factor * (0.88 + 0.24 * settings.aggressiveness);
    if (v.siren) f = 1.35;
    if (v.boost > 0) f *= 1.4;
    if (settings.rain) f *= 0.85;
    return std::min(v.spec->v_max, e.speed_limit * f);
}

double World::horizon_of(const Vehicle& v) const {
    return std::clamp(v.v * v.v / (2 * comfort_brake(v)) + 2.0 * v.v + 12.0, 16.0, 95.0);
}

void World::build_path(const Vehicle& v, double horizon, Path& out) const {
    // Stations start at the front bumper. The line drifts from where the
    // vehicle is to where it is heading, at the rate it can really manage.
    const double hl = v.half_length();
    const double step = std::max(1.1, horizon / 32.0);
    const double drift = v.d_target - v.d;
    const double reach = std::max(1.5, 1.25 * std::abs(drift) * std::max(v.v, 1.5) / v.spec->lateral_speed);
    int edge = v.edge, link = v.link;
    double base = -v.s, off = 0;  // a = base + s on the current ribbon
    out.n = 0;
    for (int k = 0; k < static_cast<int>(out.st.size()); ++k) {
        const double a = hl + k * step;
        if (k > 1 && a > horizon + hl) break;
        double s = a - base;
        while (s > net.edges[edge].length()) {
            const Edge& e = net.edges[edge];
            if (link < 0 || link >= static_cast<int>(e.links.size())) break;
            const Link& l = e.links[link];
            base += e.length();
            s -= e.length();
            off += l.offset;
            edge = l.to;
            link = v.dest >= 0 ? net.next_link(edge, v.dest, v.heavy()) : (net.edges[edge].links.empty() ? -1 : 0);
        }
        const Edge& e = net.edges[edge];
        const double t = std::min(1.0, a / reach);
        double d = v.d + drift * (t * t * (3 - 2 * t)) - off;
        if (edge != v.edge) {
            const double room = std::max(0.0, e.width / 2 - v.half_width() - 0.1);
            d = std::clamp(d, -room, room);
        }
        const Frame f = e.spine.frame(s, d);
        out.st[out.n++] = {f.p, f.u, a, f.z, d, f.curvature, edge, s};
    }
    // Between stations the corridor follows the chord, not the road tangent.
    for (int k = 0; k + 1 < out.n; ++k) out.st[k].u = (out.st[k + 1].p - out.st[k].p).unit();
}

std::vector<World::CorridorPoint> World::corridor_of(uint32_t id) const {
    std::vector<CorridorPoint> pts;
    if (const Vehicle* v = find(id)) {
        Path path;
        build_path(*v, horizon_of(*v), path);
        for (int k = 0; k < path.n; ++k) pts.push_back({path.st[k].p, path.st[k].z});
    }
    return pts;
}

// Intelligent Driver Model against one leader or stopping point.
double World::follow_accel(const Vehicle& v, double v0, double gap, double lead_speed, double gap_min) const {
    const double a_max = v.spec->a_max * (v.boost > 0 ? 1.6 : 1.0) * (settings.rain ? 0.8 : 1.0);
    const double b = comfort_brake(v);
    const double q = v.v / std::max(0.5, v0);
    const double free = v.v <= v0 ? a_max * (1 - q * q * q * q)
                                  : -b * (1 - std::max(0.0, v0) / v.v) * 2.0;
    if (gap > 1e8) return free;
    if (gap <= 0.02) return v.v > 0.05 ? -v.spec->b_max : 0.0;
    const double dv = v.v - lead_speed;
    const double want = gap_min + std::max(0.0, v.v * headway(v) + v.v * dv / (2 * std::sqrt(a_max * b)));
    double acc = std::min(free, a_max * (1 - (want / gap) * (want / gap)));
    // Tier 1 emergency braking: what it takes to match speed in the room left.
    if (dv > 0) {
        const double need = dv * dv / (2 * std::max(0.05, gap - 0.3 * gap_min));
        if (need > b) acc = std::min(acc, -need * 1.1);
    }
    return acc;
}

void World::perceive(int i) {
    Vehicle& v = vehicles_[i];
    v.lawful_wait = v.immobile();
    v.threat = {};
    if (v.immobile()) { v.accel_cmd = 0; return; }

    const ClassSpec& sp = *v.spec;
    const bool assisted = v.assist > 0;
    // Whoever has their tail in the junction behind moves up closer than usual.
    const Edge& here = net.edges[v.edge];
    const bool tail_out = !here.connector && here.circle < 0 && here.start_junction >= 0 && v.s < v.half_length() + 0.3;
    const double b = comfort_brake(v);
    double v0 = cruise_speed(v);
    // Slow down to be passed, unless the road is too narrow for that: then drive on.
    const bool passable = net.edges[v.edge].width - sp.width > 2.6;
    if (v.siren_side != 0 && !v.siren_ignored && passable) v0 = std::min(v0, v.siren_gap < 45 ? 4.5 : 8.0);
    v0 = std::min(v0, v.match_speed);

    Path path;
    build_path(v, horizon_of(v), path);

    // Bends ahead cap the speed now by what comfortable braking can still lose.
    const double corner = sp.corner_accel * (settings.rain ? 0.7 : 1.0) * (0.85 + 0.3 * v.boldness);
    double bend = 1e9;
    for (int k = 0; k < path.n; ++k) {
        const double c = std::abs(path.st[k].curvature);
        if (c < 1e-3) continue;
        const double vc2 = corner / c;
        bend = std::min(bend, std::sqrt(vc2 + 2 * 0.8 * b * std::max(0.0, path.st[k].a - v.half_length())));
    }
    v0 = std::min(v0, std::max(2.0, bend));

    double best = follow_accel(v, v0, 1e9, 0, 1);
    const auto consider = [&](const Threat& t, double gap_min, double floor = -1e9) {
        const double acc = std::max(floor, follow_accel(v, v0, t.gap, std::max(0.0, t.speed), gap_min));
        if (acc < best || (acc <= best + 1e-9 && t.gap < v.threat.gap)) { best = acc; v.threat = t; }
    };

    // ---- solid bodies in the corridor
    const double margin = assisted ? 0.03 : sp.gap_lat * 0.55 + 0.012 * v.v;
    // The nose of a long vehicle swings wide in a bend.
    double sharpest = 0;
    for (int k = 0; k < std::min(path.n, 8); ++k) sharpest = std::max(sharpest, std::abs(path.st[k].curvature));
    const double half = v.half_width() + margin + (sp.length > 7 && !assisted ? std::min(0.8, sharpest * sp.length * sp.length / 16) : 0.0);
    Aabb area;
    for (int k = 0; k < path.n; ++k) area.add(path.st[k].p, half + 0.5);
    const int nv = static_cast<int>(vehicles_.size());
    hash_.query(area, [&](uint32_t ju) {
        const int j = static_cast<int>(ju);
        if (j == i) return;
        const Aabb& bb = boxes_[j];
        if (bb.x0 > area.x1 || bb.x1 < area.x0 || bb.y0 > area.y1 || bb.y1 < area.y0) return;
        const Obb& o = body_obb(j);
        const double r = o.radius();
        for (int k = 0; k + 1 < path.n; ++k) {
            const Station& st = path.st[k];
            const double len = path.st[k + 1].a - st.a;
            const Vec2 rel = o.c - (st.p + st.u * (len / 2));
            const double reach = r + half + len / 2;
            if (rel.dot(rel) > reach * reach || std::abs(o.z - st.z) > kLevelClearance) continue;
            const double across = std::abs(o.u.cross(st.u)) * o.hl + std::abs(o.u.dot(st.u)) * o.hw;
            if (std::abs(rel.dot(st.u.right())) > half + across) continue;
            double x = clip_min_along(o, st.p, st.u, len + 0.05, half);
            // Something already beside the bumper only matters if it is really
            // in front, not merely inside the comfort margin.
            if (k == 0 && x < 0.6) x = clip_min_along(o, st.p, st.u, len + 0.05, v.half_width() + 0.03);
            if (x > 1e8) continue;
            Threat t;
            t.gap = st.a - v.half_length() + x;
            t.body = j;
            t.point = st.p + st.u * x;
            double gap_min = assisted ? 0.35 : sp.gap_long * (1.3 - 0.6 * settings.aggressiveness);
            if (j < nv) {
                const Vehicle& w = vehicles_[j];
                t.kind = ThreatKind::Vehicle;
                t.id = w.id;
                t.speed = w.v * w.obb.u.dot(st.u);
                if (tail_out) gap_min = std::min(gap_min, 0.6);
                // Leave room to pull out and round something that will not move.
                if (w.immobile()) {
                    gap_min += std::min(4.5, 0.9 * sp.length);
                    // One that stands askew narrows the way bit by bit. Stop behind its tail
                    // rather than in the wedge beside it, where nothing leads out again.
                    const double tail = st.a - v.half_length() + (o.c - st.p).dot(st.u) - std::abs(o.u.dot(st.u)) * o.hl - std::abs(o.u.cross(st.u)) * o.hw;
                    if (tail > 0) t.gap = std::min(t.gap, tail);
                }
            } else {
                t.kind = ThreatKind::Obstacle;
                t.id = obstacles_[j - nv].id;
                gap_min += std::min(4.0, 0.8 * sp.length);
            }
            const double closing = v.v - t.speed;
            t.ttc = closing > 0.05 ? std::max(0.0, t.gap) / closing : 1e9;
            consider(t, gap_min);
            break;
        }
    });

    // ---- the road narrows, or a bus bay ends
    const bool in_bay = (v.cls == VehicleClass::Bus || !magnets_.empty()) && !net.edges[v.edge].connector && v.d + v.half_width() > net.edges[v.edge].width / 2 + 0.2;
    // Lanes were closed under us: drive on slowly until there is room to get over.
    bool caught = net.edges[v.edge].works;
    for (int k = 0; k < path.n; ++k) {
        const Station& st = path.st[k];
        const Edge& e = net.edges[st.edge];
        if (e.limits.empty() && !in_bay) continue;
        double lo, hi;
        e.bounds(st.s, lo, hi);
        if (in_bay) hi += lay_by(v, e.id, st.s);
        const bool out = st.d + v.half_width() > hi + 0.15 || st.d - v.half_width() < lo - 0.15;
        if (caught && out) {
            if (k == 0) best = std::min(best, follow_accel(v, std::min(v0, 5.0), 1e9, 0, 1));
            continue;
        }
        caught = false;
        if (out) {
            Threat t;
            t.kind = ThreatKind::RoadEdge;
            t.gap = st.a - v.half_length();
            t.point = st.p;
            consider(t, std::min(3.0, 0.6 * sp.length));
            break;
        }
    }

    // ---- lawful stopping points
    const auto stop_at = [&](ThreatKind kind, double gap) {
        Threat t;
        t.kind = kind;
        t.gap = std::max(0.0, gap);
        const Station& st = path.st[0];
        t.point = st.p + st.u * t.gap;
        consider(t, 0.35);
    };
    bool stop = false;
    ThreatKind kind = ThreatKind::Signal;
    const double junction_gap = junction_stop_gap(v, stop, kind);
    if (stop) stop_at(kind, junction_gap);
    uint32_t whom = 0;
    if (const double box = box_yield_gap(i, &whom); box < 1e8) stop_at(ThreatKind::Yield, box);
    for (int c : net.edges[v.edge].crosswalks) {
        const Crosswalk& cw = net.crosswalks[c];
        if (!cw.warning() && !cw.walking()) continue;
        for (const CrosswalkStop& cs : cw.stops) {
            if (cs.edge != v.edge) continue;
            const double gap = cs.s - (v.s + v.half_length());
            if (gap < -0.8 || (cw.warning() && v.v * v.v / (2 * std::max(0.3, gap)) > b * 1.25)) continue;
            if (gap < 80) stop_at(ThreatKind::Crosswalk, gap);
        }
    }
    BusStop bs;
    if (double gap; berth(v, bs, gap)) {
        if (gap > -1.0) stop_at(ThreatKind::BusStop, gap + 0.2);
        const bool there = std::abs(gap) < 1.6 && v.v < 0.2;
        if (there) v.dwell += kDt;
        if ((there && v.dwell > bs.dwell) || gap < -1.0) {
            if (v.bus_stop >= 0) { v.bus_stop = -1; v.dwell = there ? 0 : v.dwell; }
            else if (v.scene >= 0) { v.scene = -1; v.siren = false; v.dwell = 0; }
            else {
                if (Magnet* m = magnet(v.magnet); m && there) ++m->arrivals;
                leave_berth(v);
            }
        }
    }

    // ---- courtesy: open a gap for someone ahead who must get into this strip
    if (v.merge_want == 0 && !v.siren && (net.edges[v.edge].circle < 0 || v.v > 3)) {  // a ring keeps moving
        for (int j : on_edge_[v.edge]) {
            const Vehicle& w = vehicles_[j];
            // Whoever has waited for long is let in even by those who feel they have done their share.
            if (j == i || w.merge_want == 0 || w.immobile() || (v.courtesy < 0 && w.assist <= 0)) continue;
            // Someone cleared to enter the junction does not wait for someone who
            // is held at its line: they may in turn be waiting for us.
            if (w.grant < 0 && (v.grant >= 0 || w.threat.kind == ThreatKind::Yield || w.threat.kind == ThreatKind::Signal || w.threat.kind == ThreatKind::Crosswalk)) continue;
            const double ahead = w.s - v.s;
            if (ahead < 0.3 * sp.length || ahead > 14 + v.v) continue;
            if (std::abs(w.d - v.d) > 5.5 || (w.merge_want > 0) != (v.d > w.d)) continue;
            // Are we in the strip they want, or in one they must cross to get there?
            const double reach = w.half_width() + v.half_width() + 0.6;
            if (v.d < std::min(w.d, w.merge_d) - reach || v.d > std::max(w.d, w.merge_d) + reach) continue;
            Threat t;
            t.kind = ThreatKind::Merge;
            t.gap = ahead - w.half_length() - v.half_length();
            // Already beside them, holding back opens nothing: drive on and out of their way.
            if (t.gap < 0.4 && v.v < 1.0 && w.v < 1.0) continue;
            t.gap = std::max(0.6, t.gap);
            t.speed = w.v;
            t.body = j;
            t.id = w.id;
            t.point = w.pose.p;
            consider(t, sp.gap_long, -1.6);
        }
    }

    v.accel_cmd = std::clamp(best, -sp.b_max * (settings.rain ? 0.65 : 1.0), sp.a_max * (v.boost > 0 ? 1.6 : 1.0));

    // ---- is standing here legitimate? The answer travels back along the queue.
    switch (v.threat.kind) {
        case ThreatKind::Signal: case ThreatKind::Crosswalk: case ThreatKind::BusStop:
            v.lawful_wait = v.threat.gap < 15;  // a red light far down an empty road is no reason to stand here
            break;
        case ThreatKind::Vehicle:
            v.lawful_wait = vehicles_[v.threat.body].lawful_wait && (!vehicles_[v.threat.body].immobile() || v.boxed_in) && !sweeps_past(v, vehicles_[v.threat.body]);
            break;
        case ThreatKind::Merge:  // the one we are letting in stands in the same red-light queue
            v.lawful_wait = vehicles_[v.threat.body].lawful_wait && !vehicles_[v.threat.body].immobile();
            break;
        case ThreatKind::Obstacle:
            v.lawful_wait = v.boxed_in;
            break;
        case ThreatKind::Yield: {  // at a roundabout, or in the queue for one: until it is our turn
            const Edge &at = net.edges[v.edge], &path = at.connector || v.link < 0 ? at : net.edges[at.links[v.link].to];
            if (at.connector) v.waiting_for = whom;
            // Unless they wait for us in turn: standing in their way is no courtesy.
            v.lawful_wait = (entering(path) && !in_a_circle(v)) || (path.connector && !at.connector && v.exit_blocked && joins_queue(path));
            break;
        }
        default: break;
    }
    // The reason has to be a real one at the far end. Vehicles that wait for each
    // other in a ring would vouch for each other for ever: there the count never
    // stops growing.
    const bool second_hand = v.threat.kind == ThreatKind::Vehicle || v.threat.kind == ThreatKind::Merge;
    v.lawful_hops = v.lawful_wait && second_hand ? vehicles_[v.threat.body].lawful_hops + 1 : 0;
    if (v.lawful_hops > kLongestQueue) v.lawful_wait = false;
}

}  // namespace sim
