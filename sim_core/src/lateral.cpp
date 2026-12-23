// Where across the road to be.
//
// Every candidate offset is scored in one currency, metres per second:
//   + the speed its strip would allow            (gap seeking, overtaking)
//   - distance from the nearest lane centre      (soft lane discipline)
//   - being outside the lanes the next turn needs, growing as it approaches
//   - moving at all                              (keeps vehicles from dithering)
// Neighbours alongside bound the search, so a vehicle never plans to go through
// one, and is pushed back out when it is too close: that is the repulsion.
#include "sim_core/world.hpp"

namespace sim {

namespace {
constexpr double kInside = 1.0;     // m/s that a metre further in is worth to whoever goes on round
constexpr double kExitLane = 45;     // m before the exit of a roundabout to start moving out
}

void World::gather_neighbours(int i, double back, double ahead, std::vector<Neighbour>& out) const {
    const Vehicle& v = vehicles_[i];
    out.clear();
    const int nv = static_cast<int>(vehicles_.size());
    const auto add_edge = [&](int edge, double base, double off) {
        for (int j : on_edge_[edge]) {
            if (j == i) continue;
            const Vehicle& w = vehicles_[j];
            const double a = base + w.s;
            if (a < -back || a > ahead) continue;
            out.push_back({a, w.d + off, w.road_hl(), w.road_hw(), w.v, j, w.immobile()});
        }
        for (std::size_t k = 0; k < obstacles_.size(); ++k)
            for (const auto& on : obstacles_[k].on) {
                if (on.edge != edge) continue;
                const double a = base + on.s;
                if (a < -back || a > ahead) continue;
                out.push_back({a, on.d + off, on.hl, on.hw, 0, nv + static_cast<int>(k), true});
            }
    };
    // Where a way out runs along with the ring, those on the other path are beside us too.
    const auto add_fork = [&](int edge, double base, double off) {
        const Edge& c = net.edges[edge];
        if (!c.connector || net.edges[c.from].circle < 0) return;
        const auto& links = net.edges[c.from].links;
        for (const Link& own : links) {
            if (own.to != edge) continue;
            for (const Link& l : links) {
                if (l.to == edge) continue;
                const double together = std::min(c.along_ring, net.edges[l.to].along_ring);
                for (int j : on_edge_[l.to]) {
                    const Vehicle& w = vehicles_[j];
                    const double a = base + w.s;
                    if (j == i || w.s > together || a < -back || a > ahead) continue;
                    out.push_back({a, w.d + off + l.offset - own.offset, w.road_hl(), w.road_hw(), w.v, j, w.immobile()});
                }
            }
        }
    };
    add_edge(v.edge, -v.s, 0);
    if (v.s < net.edges[v.edge].along_ring) add_fork(v.edge, -v.s, 0);
    // Ribbons ahead on this vehicle's route
    int edge = v.edge, link = v.link;
    double base = net.edges[edge].length() - v.s, off = 0;
    while (base < ahead && link >= 0 && link < static_cast<int>(net.edges[edge].links.size())) {
        const Link& l = net.edges[edge].links[link];
        off += l.offset;
        edge = l.to;
        add_edge(edge, base, off);
        add_fork(edge, base, off);
        base += net.edges[edge].length();
        link = v.dest >= 0 ? net.next_link(edge, v.dest, v.heavy()) : -1;
    }
    // Ribbons behind that feed this one
    if (v.s < back)
        for (int p : net.edges[v.edge].incoming)
            for (const Link& l : net.edges[p].links)
                if (l.to == v.edge) add_edge(p, -net.edges[p].length() - v.s, -l.offset);
}

void World::plan_lateral(int i) {
    Vehicle& v = vehicles_[i];
    if (v.immobile()) return;
    const ClassSpec& sp = *v.spec;
    const Edge& e = net.edges[v.edge];
    const double hl = v.half_length(), hw = v.half_width();
    const double look = std::max(30.0, v.v * 5.5);

    // Drivable interval here. Only a bus about to use a bay may enter it.
    double lo = -e.width / 2, hi = e.width / 2;
    if (!e.limits.empty()) {
        double l2, h2;
        e.bounds(v.s, l2, h2);
        lo = std::max(lo, l2); hi = std::min(hi, h2);
    }
    BusStop stop;
    double to_stop;
    const BusStop* bay = berth(v, stop, to_stop) && stop.edge == v.edge ? &stop : nullptr;
    const bool in_bay = e.id >= 0 && v.d + hw > e.width / 2 + 0.05;
    if (bay && v.s > bay->bay0 && v.s < bay->bay1) hi += bay->bay_width;
    const double kerb = 0.12;
    double dmin = lo + hw + kerb, dmax = hi - hw - kerb;
    if (dmin > dmax) dmin = dmax = (lo + hi) / 2;

    auto& nb = scratch_;
    gather_neighbours(i, 30.0, look + 40, nb);

    // ---- bodies alongside bound how far we may move either way
    const double tight = v.assist > 0 ? 0.3 : 1.0;
    const double side = tight * (sp.gap_lat + 0.012 * v.v) * (1.15 - 0.3 * settings.aggressiveness);
    double left = dmin, right = dmax;
    bool left_blocked = false, right_blocked = false;
    double blocker_speed = 1e9;
    for (const Neighbour& n : nb) {
        const double dv = v.v - n.v;
        const double front = 0.35 + 0.45 * std::max(0.0, dv);
        const bool queue = v.v < 1.0 && n.v < 1.0;
        const double rear = queue ? 0.05 : 0.35 + (1.3 - 0.6 * settings.aggressiveness) * std::max(0.0, -dv) + 0.06 * n.v;
        if (n.a - n.hl > hl + front || n.a + n.hl < -hl - rear) continue;
        // In a standing queue whoever is at our rear bumper is behind us, not beside us, even when touching it.
        if (queue && n.a + n.hl < -hl + 0.15 && std::abs(n.d - v.d) < n.hw + hw) continue;
        if (n.d >= v.d) {
            const double lim = n.d - n.hw - hw - side;
            if (lim < right) { right = lim; right_blocked = true; if (!n.solid) blocker_speed = std::min(blocker_speed, n.v); }
        } else {
            const double lim = n.d + n.hw + hw + side;
            if (lim > left) { left = lim; left_blocked = true; if (!n.solid) blocker_speed = std::min(blocker_speed, n.v); }
        }
    }
    if (left > right) left = right = std::clamp((left + right) / 2, dmin, dmax);

    const auto dead_end = [&](double d) {  // something immovable in this strip
        for (const Neighbour& n : nb)
            if (n.solid && n.a > 0 && n.a < 90 && std::abs(n.d - d) < n.hw + hw + side * 0.8) return true;
        return false;
    };

    const bool solids_ahead = std::any_of(nb.begin(), nb.end(), [](const Neighbour& n) { return n.solid && n.a > 0 && n.a < 90; });
    // How far a strip is from the nearest one that leads past whatever is in the way.
    std::array<double, 48> open_strips{};
    int open_count = 0;
    if (solids_ahead) for (double d = dmin; d <= dmax + 1e-9 && open_count < 48; d += 0.35) if (!dead_end(d)) open_strips[open_count++] = d;
    const auto detour = [&](double d) {
        double best = open_count ? 1e9 : 0.0;
        for (int k = 0; k < open_count; ++k) best = std::min(best, std::abs(open_strips[k] - d));
        return best;
    };

    // ---- clearing a corridor for a siren outranks everything else, except
    //      getting past a blockage: stopping behind one helps nobody
    v.siren_ignored = v.siren_side != 0 && dead_end(v.d);
    if (v.siren_side != 0 && !v.siren_ignored) {
        const double want = v.siren_side > 0 ? dmax : dmin;
        v.d_target = dead_end(want) ? std::clamp(v.d, left, right) : std::clamp(want, left, right);
        v.blinker = v.siren_side;
        v.merge_want = 0;
        v.match_speed = 1e9;
        return;
    }

    // ---- what the route needs: the strip each coming turn starts from, carried
    //      back into this ribbon's coordinates
    struct Need { double lo, hi, dist; };
    std::array<Need, 4> needs{};
    int need_count = 0;
    int leaves_ring = -1, leaves_from = -1;  // the way out of a roundabout, and the street it starts from
    double to_ring = e.circle >= 0 ? 0 : 1e9, to_exit = 1e9;
    if (e.connector && e.circle < 0 && v.s < e.along_ring) { leaves_ring = e.id; leaves_from = e.from; to_exit = 0; }
    const double to_end = std::max(0.0, e.length() - v.s - hl);
    {
        int edge = v.edge, link = v.link;
        double off = 0, dist = to_end;
        while (need_count < 4 && dist < 140 && link >= 0 && link < static_cast<int>(net.edges[edge].links.size())) {
            const Edge& from = net.edges[edge];
            const Link& l = from.links[link];
            const Edge& next = net.edges[l.to];
            off += l.offset;
            if (next.circle >= 0) to_ring = std::min(to_ring, dist + (from.connector ? 0.0 : next.length()));
            if (from.circle >= 0 && next.circle < 0) { leaves_ring = l.to; leaves_from = edge; to_exit = dist; }
            if (next.width < from.width - 0.1) {
                const double room = std::max(0.0, next.width / 2 - hw - 0.1);
                Need n{off - room, off + room, dist};
                // Turning riders take the outside of a shared lane, so that
                // nobody going straight is between them and the turn.
                if (v.cls == VehicleClass::Motorbike && l.turn == Turn::Right) n.lo = off + 0.3 * room;
                if (v.cls == VehicleClass::Motorbike && l.turn == Turn::Left) n.hi = off - 0.3 * room;
                needs[need_count++] = n;
                break;  // beyond a narrowing the offsets no longer apply here
            }
            dist += next.length();
            edge = l.to;
            link = v.dest >= 0 ? net.next_link(edge, v.dest, v.heavy()) : -1;
        }
    }
    // On a ring, keep to the inside until our exit comes up: the outside is for
    // those who are getting in and out.
    // It starts before getting in: left for going round, right for leaving soon.
    const bool ring_next = e.circle >= 0 || to_ring < 60;
    double early = kExitLane * (1 + v.missed);
    if (e.circle >= 0 && need_count) early = std::max(early, 12 + 1.4 * v.v * std::max(0.0, needs[need_count - 1].lo - v.d) / (0.75 * sp.lateral_speed));
    const bool circulating = ring_next && to_exit > (e.circle >= 0 ? early : to_ring + kExitLane);
    if (circulating && e.circle >= 0) need_count = 0;
    const double inside = !ring_next ? 0.0 : circulating ? kInside : -kInside;
    const double bus_d = bay && v.s > bay->bay0 - 45 ? std::min(hi, e.width / 2 + (v.s > bay->bay0 ? bay->bay_width : 0)) - hw - 0.25 : 1e9;

    const double v0 = std::min(cruise_speed(v), std::max(3.0, v.v + 6.0));
    const double lw = e.lane_width();
    const double paint = sp.lane_discipline * (0.4 + 1.2 * settings.discipline) * 3.4;
    const double inertia = 0.35 + 0.5 * sp.lane_discipline;
    const double tau = v.cls == VehicleClass::Motorbike ? 1.8 : 2.8;

    const auto strip_speed = [&](double d) {
        double best = v0;
        for (const Neighbour& n : nb) {
            if (n.a + n.hl < hl) continue;
            if (std::abs(n.d - d) >= n.hw + hw + side * 0.8) continue;
            const double gap = std::max(0.0, n.a - n.hl - hl - sp.gap_long);
            best = std::min(best, n.v + gap / (n.solid ? 5.5 : tau));
        }
        return best;
    };
    // Out of the junction first, into the lane for the next turn later: metres by
    // which our tail would stay behind in the junction if we queued in this strip.
    const double to_clear = !e.connector && e.start_junction >= 0 ? hl + 0.5 - v.s : 0.0;
    const auto tail_left = [&](double d) {
        double most = 0;
        for (const Neighbour& n : nb)
            if (n.a > 0 && n.v < 1.0 && std::abs(n.d - d) < n.hw + hw + side * 0.8) most = std::max(most, to_clear - std::max(0.0, n.a - n.hl - hl - sp.gap_long));
        return most;
    };
    const auto cost_of = [&](double d, double strip) {  // strip: the speed the strip allows, or 0
        double u = strip;
        if (to_clear > 0) if (const double left_in = tail_left(d); left_in > 0) u -= 4.0 + 3.0 * left_in;
        if (!e.connector) {
            const double lane = std::floor((d + e.width / 2) / lw);
            const double c = -e.width / 2 + (std::clamp(lane, 0.0, e.lanes - 1.0) + 0.5) * lw;
            const double x = (d - c) / (lw / 2);
            u -= paint * x * x;
        } else {
            // Through a junction, hold the line you came in on.
            u -= 3.0 * sp.lane_discipline * std::abs(d - v.d);
        }
        for (int k = 0; k < need_count; ++k) {
            const double off = std::max({0.0, needs[k].lo - d, d - needs[k].hi});
            if (off > 0) u -= off * (1.2 + 170.0 / (needs[k].dist + 7.0));
        }
        // A strip with something immovable in it leads nowhere, whatever turn it
        // would have been right for. Every step towards one that does is worth taking.
        if (solids_ahead && dead_end(d)) u -= 30 + 2.0 * detour(d);
        u -= inside * d;
        if (!e.limits.empty()) {
            for (double x = 8; x < 170; x += 9) {
                double l2, h2;
                e.bounds(v.s + x, l2, h2);
                const double out = std::max({0.0, l2 + hw + 0.1 - d, d - (h2 - hw - 0.1)});
                if (out > 0.05) { u -= std::min(out, 2.0) * (1.0 + 150.0 / (x + 6.0)); break; }
            }
        }
        if (bus_d < 1e8) u -= 6.0 * std::abs(d - bus_d);
        u -= inertia * std::abs(d - v.d);
        if (std::abs(d - v.d_target) < 0.3) u += 0.45;
        return u;
    };

    // ---- best reachable strip, and the best strip if nobody were alongside
    const double grid = v.cls == VehicleClass::Motorbike ? 0.35 : 0.5;
    double best_u = -1e18, best_d = std::clamp(v.d, left, right);
    double free_u = -1e18, free_d = v.d;
    double open_speed = 0;
    const auto offer = [&](double d) {
        const double strip = strip_speed(d), u = cost_of(d, strip);
        if (u > free_u) { free_u = u; free_d = d; }
        if (d >= left - 1e-9 && d <= right + 1e-9 && u > best_u) { best_u = u; best_d = d; }
        open_speed = std::max(open_speed, strip);
    };
    for (double d = dmin; d <= dmax + 1e-9; d += grid) offer(d);
    offer(dmax);
    offer(std::clamp(v.d, dmin, dmax));
    offer(std::clamp(v.d, left, right));
    if (!e.connector) for (int k = 0; k < e.lanes; ++k) if (e.lane_center(k) >= dmin && e.lane_center(k) <= dmax) offer(e.lane_center(k));
    offer(left);
    offer(right);
    v.boxed_in = open_speed < 1.0;

    // Move only for a reason: a small gain is not worth crossing half a lane.
    const double stay = cost_of(std::clamp(v.d_target, left, right), strip_speed(std::clamp(v.d_target, left, right)));
    if (best_u < stay + 0.35 && v.assist <= 0) best_d = std::clamp(v.d_target, left, right);
    v.d_target = best_d;

    // ---- must get over but someone is in the way: signal, drop back, and let
    //      the vehicles behind open a gap (see "courtesy" in perception.cpp)
    v.merge_want = 0;
    v.match_speed = 1e9;
    const double wish = free_d - v.d;
    const bool mandatory = cost_of(v.d, 0) < cost_of(free_d, 0) - 4.0 || (dead_end(v.d) && !dead_end(free_d));
    if (mandatory && std::abs(wish) > 0.6 && std::abs(best_d - free_d) > 0.5) {
        v.merge_want = wish > 0 ? 1 : -1;
        v.merge_d = free_d;
        if ((wish > 0 ? right_blocked : left_blocked) && blocker_speed < 1e8 && v.v > 2.0)
            v.match_speed = std::max(1.5, blocker_speed - 1.5);
    }

    // ---- about to leave a ring, with somebody on the outside who stays on it:
    //      settle who goes first before it comes to that
    if (leaves_ring >= 0 && to_exit < 25 && !v.siren)
        for (const Neighbour& n : nb) {
            if (n.solid || n.d < v.d + 0.3 || n.a + n.hl < -hl - 1.0 || n.a - n.hl > hl + 0.5) continue;
            Vehicle& w = vehicles_[n.body];
            const int l = w.dest >= 0 ? net.next_link(leaves_from, w.dest, w.heavy()) : -1;
            const int by = net.edges[w.edge].connector && net.edges[w.edge].from == leaves_from ? w.edge : l >= 0 ? net.edges[leaves_from].links[l].to : -1;
            if (by >= 0 && net.edges[by].along_ring < net.edges[leaves_ring].along_ring + 3) continue;  // leaves here too
            sort_out(v, w, n.a + n.hl < hl);
        }

    const double shift = v.d_target - v.d;
    if (std::abs(shift) > (v.cls == VehicleClass::Motorbike ? 0.9 : 0.7)) v.blinker = shift > 0 ? 1 : -1;
    else if (v.merge_want) v.blinker = v.merge_want;
    else if (to_end < 45 && v.link >= 0 && !e.connector && !e.links.empty()) {
        const Turn t = e.links[v.link].turn;
        v.blinker = t == Turn::Left ? -1 : (t == Turn::Right || t == Turn::Exit ? 1 : 0);
    } else if (e.connector) {
        v.blinker = e.turn == Turn::Left ? -1 : (e.turn == Turn::Right || e.turn == Turn::Exit ? 1 : 0);
    } else v.blinker = 0;
    if (in_bay && !bay) v.blinker = -1;
}

}  // namespace sim
