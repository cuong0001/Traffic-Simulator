// Who may enter a junction, and in what order.
//
// A vehicle needs a grant to pass the stop line. A grant is refused while
//   - the signal is against it,
//   - its time in any shared stretch would overlap that of a vehicle already
//     granted,
//   - higher-priority traffic would arrive first,
//   - there is no room to leave on the far side.
// Grants are numbered. Inside the box the higher number waits for the lower, so
// "waits for" can never form a ring.
#include "sim_core/world.hpp"

namespace sim {

namespace {
// Seconds to cover `dist` from speed v, accelerating at a up to vmax.
double travel_time(double dist, double v, double a, double vmax) {
    if (dist <= 0) return 0;
    vmax = std::max(vmax, 0.5);
    v = std::min(v, vmax);
    const double ta = (vmax - v) / a, da = (v + vmax) / 2 * ta;
    if (dist > da) return ta + (dist - da) / vmax;
    return (-v + std::sqrt(v * v + 2 * a * dist)) / a;
}
constexpr double kStarved = 15.0;    // s at the line after which others hold back for you
constexpr double kRingTurn = 18.0;   // the same for the next space on a ring
constexpr double kStopAhead = 0.25;  // m of slack when checking "is it past the line"
}  // namespace

double World::connector_speed(const Vehicle& v, const Edge& c) const {
    return std::min(cruise_speed(v), std::sqrt(v.spec->corner_accel / std::max(c.max_curvature, 1e-4)));
}

void World::update_junctions() {
    for (auto& o : occupants_) o.clear();
    for (auto& a : approaching_) a.clear();
    for (int i = 0; i < static_cast<int>(vehicles_.size()); ++i) {
        Vehicle& v = vehicles_[i];
        const Edge& e = net.edges[v.edge];
        if (e.connector) {
            occupants_[e.id].push_back({i, v.s});
            continue;
        }
        if (v.grant >= 0) {
            const Edge& c = net.edges[v.grant];
            if (c.from == v.edge && v.link >= 0 && e.links[v.link].to == v.grant) {
                occupants_[c.id].push_back({i, v.s - e.length()});
            } else if (c.to == v.edge && v.s < v.half_length() + 1.0) {
                occupants_[c.id].push_back({i, c.length() + v.s});  // the tail is still inside
            } else {
                v.grant = -1;
            }
        }
        if (v.grant < 0 && v.link >= 0 && e.end_junction >= 0) {
            const int c = e.links[v.link].to;
            if (net.edges[c].connector) approaching_[c].push_back(i);
        }
    }
}

// Somebody beside us on the same approach whose path crosses ours: a car turning
// right with a motorbike on its right that is going straight on. The one that
// turns waits until the other has drawn clear.
int World::hooked_by(int i, int cid, double dist) const {
    const Vehicle& v = vehicles_[i];
    const Edge& from = net.edges[v.edge];
    const auto rank = [](Turn t) { return t == Turn::Left ? -1 : (t == Turn::Right || t == Turn::Exit ? 1 : 0); };
    const int mine = rank(net.edges[cid].turn);
    const double hl = v.half_length(), at = -dist - hl;  // our s, measured from the junction edge
    for (const Link& l : from.links) {
        const Edge& c = net.edges[l.to];
        const int theirs = rank(c.turn);
        if (!c.connector || theirs == mine) continue;
        const auto crosses = [&](const Vehicle& w, double d, double s) {
            if (w.immobile() || (d - v.d) * (theirs - mine) >= 0) return false;
            if (s + w.half_length() < at - hl - 1.0 || s - w.half_length() > at + hl) return false;  // well behind, or clear ahead
            if (std::abs(mine) != std::abs(theirs)) return mine != 0;
            return s > at || (s == at && w.id < v.id);
        };
        for (const Occupant& q : occupants_[l.to])
            if (q.veh != i && q.s < c.length() && crosses(vehicles_[q.veh], vehicles_[q.veh].d + (vehicles_[q.veh].edge == l.to ? l.offset : 0.0), q.s)) return q.veh;
        for (int j : approaching_[l.to])
            if (j != i && vehicles_[j].wait < 8 && crosses(vehicles_[j], vehicles_[j].d, vehicles_[j].s - from.length())) return j;
    }
    return -1;
}

// Entering a ring puts you beside, not in front of, somebody on an inner line.
// True when the two paths join the same ribbon and the entrant stays outside.
bool World::side_by_side(const Vehicle& v, const Edge& c, const Vehicle& w, const Edge& o) const {
    if (c.to != o.to || (c.turn == Turn::Merge) == (o.turn == Turn::Merge)) return false;
    const auto out = [&](const Vehicle& q, const Edge& path) {
        double d = q.d;
        if (q.edge == path.from && q.link >= 0) d -= net.edges[path.from].links[q.link].offset;
        return q.edge == path.to ? d : d - path.links[0].offset;
    };
    const bool entering = c.turn == Turn::Merge;
    const double outer = entering ? out(v, c) : out(w, o), inner = entering ? out(w, o) : out(v, c);
    const double heavy = std::max(v.spec->length, w.spec->length) > 7 ? 0.5 : 0.0;
    return outer - inner > v.half_width() + w.half_width() + 0.7 + heavy;
}

bool World::may_enter(int i, int cid, double dist) {
    Vehicle& v = vehicles_[i];
    const Edge& c = net.edges[cid];
    const double hl = v.half_length();
    const double a = v.spec->a_max * 0.75;
    const double vt = connector_speed(v, c);
    const bool impatient = v.wait > v.spec->patience;
    const double margin = (v.assist > 0 ? 0.0 : impatient ? 0.35 : 0.9) * (1.3 - 0.6 * settings.aggressiveness);
    v.exit_blocked = false;
    v.waiting_for = 0;
    if (v.wait < 8 && !v.siren && !v.in_the_way)
        if (const int w = hooked_by(i, cid, dist); w >= 0) { v.waiting_for = vehicles_[w].id; return false; }

    // ---- a roundabout only keeps moving while its ring has slack, so entrants
    //      are metered by how full the stretch they would join is
    if (c.turn == Turn::Merge) {
        const Edge& ring = net.edges[c.to];
        double used = 0;
        for (int j : on_edge_[ring.id]) used += (vehicles_[j].spec->length + 1.5) * vehicles_[j].spec->width / 1.8;
        for (int o : net.junctions[c.junction].connectors)
            if (net.edges[o].to == c.to)
                for (const Occupant& q : occupants_[o])
                    if (q.veh != i && q.s < net.edges[o].length()) used += (vehicles_[q.veh].spec->length + 1.5) * vehicles_[q.veh].spec->width / 1.8;
        const double capacity = ring.length() * ring.lanes;
        if (used > 0 && used + v.spec->length * v.spec->width / 1.8 > std::clamp(0.72 + 0.03 * (v.wait - 15), 0.72, 1.3) * capacity) { v.exit_blocked = true; return false; }
    }

    // ---- room to leave. Moving traffic will have moved on by then. Traffic
    //      already on a ring may queue in it: only entrants cross its path.
    if (c.turn == Turn::Merge || !net.junctions[c.junction].roundabout) {
        const Edge& out = net.edges[c.to];
        const double exit_d = -c.links[0].offset;
        double room = 1e9;
        const auto in_strip = [&](double d, double hw) { return std::abs(d - exit_d) < hw + c.width / 2 - 0.3; };
        for (int j : on_edge_[out.id]) {
            const Vehicle& w = vehicles_[j];
            if (w.s > 32 || w.v > 2.5 || !in_strip(w.d, w.half_width())) continue;
            if (c.width > 5 && w.spec->width < 1 && v.cls != VehicleClass::Bus) continue;  // one scooter does not fill two lanes
            room = std::min(room, w.s - w.half_length());
        }
        if (room < 1e8) {
            const double lanes = std::max(1.0, std::floor(c.width / 3.2));
            double queued = 0;
            for (int o : net.junctions[c.junction].connectors) {
                if (net.edges[o].to != c.to) continue;
                for (const Occupant& q : occupants_[o])
                    if (q.veh != i && q.s < net.edges[o].length()) queued += (vehicles_[q.veh].spec->length + 1.0) * vehicles_[q.veh].spec->width / 1.8;
            }
            if (room - queued / lanes < v.spec->length + 1.0) { v.exit_blocked = true; return v.assist > 0 && room > 1.0; }
        }
    }

    for (const Conflict& k : c.conflicts) {
        const Edge& o = net.edges[k.other];
        const double t_in = travel_time(dist + k.s0, v.v, a, vt);
        const double t_out = travel_time(dist + k.s1 + 2 * hl, v.v, a, vt);
        // ---- vehicles that already hold a grant
        for (const Occupant& q : occupants_[k.other]) {
            const Vehicle& w = vehicles_[q.veh];
            const double whl = w.half_length();
            if (q.s - whl > k.o1 + 0.3) continue;  // already past
            if (side_by_side(v, c, w, o)) continue;
            const double wt = connector_speed(w, o);
            const double w_in = travel_time(k.o0 - q.s - whl, w.v, w.spec->a_max, wt * 1.1);
            const double w_out = travel_time(k.o1 - q.s + whl, std::max(w.v, 0.5), w.spec->a_max * 0.5, wt * 0.85);
            if (t_in < w_out + margin && w_in < t_out + margin) { v.waiting_for = w.id; return false; }
        }
        // ---- higher-priority traffic that has yet to ask
        const int mine = v.siren ? 100 : c.priority;
        for (int j : approaching_[k.other]) {
            const Vehicle& w = vehicles_[j];
            const int theirs = w.siren ? 100 : o.priority;
            if (theirs <= mine || w.immobile() || w.exit_blocked || side_by_side(v, c, w, o)) continue;
            const Edge& from = net.edges[o.from];
            if (o.signal_group >= 0 && !w.siren && net.junctions[o.junction].signal >= 0 &&
                net.signals[net.junctions[o.junction].signal].light(o.signal_group) != Light::Green) continue;
            // They hold no grant, so they are going to stop at their line anyway,
            // and once we are starved they are being held there for us.
            if (v.wait > kStarved && !w.siren && c.turn != Turn::Merge) continue;
            const double wd = from.length() - w.s - w.half_length();
            // Standing in a queue it is not about to arrive, siren or no siren.
            if (w.v < 2 && w.threat.kind == ThreatKind::Vehicle && w.threat.gap < wd) continue;
            const double wt = connector_speed(w, o);
            const double w_in = travel_time(wd + k.o0, w.v, w.spec->a_max, wt);
            if (w_in > t_out + margin + 0.4) continue;
            // After waiting long enough, go if they can comfortably let us.
            if ((impatient || v.assist > 0) && !w.siren && wd > w.v * w.v / (2 * comfort_brake(w)) + w.v * 0.6 + 2) continue;
            v.waiting_for = w.id;
            return false;
        }
    }
    return true;
}

void World::request_grants() {
    // Longest wait first (to the half second), then nearest: a starved approach
    // gets its turn.
    auto& req = requests_;
    req.clear();
    for (Vehicle& v : vehicles_) v.in_the_way = false;
    for (const Vehicle& v : vehicles_) {
        if (v.grant < 0 || v.v > 0.5 || !v.touching) continue;
        for (int j : on_edge_[net.edges[v.grant].from])
            if (vehicles_[j].id == v.touching && vehicles_[j].grant < 0) vehicles_[j].in_the_way = true;
    }
    for (int i = 0; i < static_cast<int>(vehicles_.size()); ++i) {
        Vehicle& v = vehicles_[i];
        const Edge& e = net.edges[v.edge];
        if (e.connector || e.end_junction < 0 || v.link < 0) continue;
        const int cid = e.links[v.link].to;
        const Edge& c = net.edges[cid];
        if (!c.connector || v.immobile()) continue;
        const double front = v.s + v.half_length();
        const double dist = e.length() - front;
        const int sig = net.junctions[c.junction].signal;

        // Behind someone who has not been let in, a grant would be useless to us
        // and would hold up everybody it conflicts with.
        bool stuck_behind = false;
        if (v.threat.kind == ThreatKind::Vehicle && v.threat.gap < dist && v.v < 3.0) {
            Vehicle* w = v.threat.body >= 0 && v.threat.body < static_cast<int>(vehicles_.size()) ? &vehicles_[v.threat.body] : nullptr;
            stuck_behind = w && w->id == v.threat.id && w->edge == v.edge && w->grant < 0 && w->v < 1.0;
        }
        if (stuck_behind) {
            v.grant = -1;
            // A rider who filters to the front speaks for the queue behind, or
            // each new one would start the approach's waiting time from zero.
            Vehicle& w = vehicles_[v.threat.body];
            if (w.link == v.link) w.wait = std::max(w.wait, v.wait);
        }

        if (v.grant >= 0) {
            // Amber: a granted vehicle that can still stop in comfort gives it up.
            const double line = v.cls == VehicleClass::Motorbike ? e.stop_line_bike : e.stop_line;
            if (sig >= 0 && c.signal_group >= 0 && !v.siren && front < line - 0.3) {
                const Light l = net.signals[sig].light(c.signal_group);
                const double room = line - front;
                if (l != Light::Green && (l == Light::Red || v.v * v.v / (2 * room) < comfort_brake(v))) v.grant = -1;
            }
            continue;
        }
        if (!net.enterable(cid)) continue;  // closed or forbidden since it was chosen
        const double back = e.length() - e.stop_line;  // how far before the junction the line is
        const double ask = v.v * v.v / (2 * comfort_brake(v)) * 1.15 + v.v * 0.8 + std::max(9.0, back + 3.0);
        if (dist < ask && !stuck_behind) req.push_back({i, v.in_the_way ? 1 << 20 : static_cast<int>(v.wait * 2), dist});
        if (v.v < 1.0 && dist < std::max(15.0, back + 8.0)) v.wait += kDt;
    }
    std::sort(req.begin(), req.end(), [](const Request& a, const Request& b) {
        if (a.turn != b.turn) return a.turn > b.turn;
        return a.dist != b.dist ? a.dist < b.dist : a.i < b.i;
    });
    reserved_.clear();
    reserved_rings_.clear();
    for (const Request& r : req) {
        Vehicle& v = vehicles_[r.i];
        const Edge& e = net.edges[v.edge];
        const int cid = e.links[v.link].to;
        const Edge& c = net.edges[cid];
        // Lined up with the path we want to take?
        const double off = std::abs(v.d - e.links[v.link].offset) - (c.width / 2 - v.half_width());
        // Whoever has stood astride two lanes for long is let through as he is.
        if (off > (v.misaligned_ticks >= kGiveUpLane ? 2.0 + 0.005 * (v.misaligned_ticks - kGiveUpLane) : 0.7)) continue;
        const int sig = net.junctions[c.junction].signal;
        if (sig >= 0 && c.signal_group >= 0 && !v.siren) {
            const Light l = net.signals[sig].light(c.signal_group);
            if (l == Light::Red) continue;
            if (l == Light::Yellow) {
                const double line = v.cls == VehicleClass::Motorbike ? e.stop_line_bike : e.stop_line;
                const double room = std::max(0.3, line - v.s - v.half_length());
                if (v.v * v.v / (2 * room) < comfort_brake(v) * 1.1) continue;
            }
        }
        // Somebody who has waited far too long is next: nobody new crosses their
        // path. Requests come longest wait first, so they are already listed.
        const bool give_way = !v.siren && std::any_of(reserved_.begin(), reserved_.end(), [&](int o) {
            return o != cid && std::any_of(c.conflicts.begin(), c.conflicts.end(), [&](const Conflict& k) { return k.other == o; });
        });
        if (give_way && !v.in_the_way) continue;
        // Likewise for room on a ring: whoever is starved gets the next space,
        // so entries feeding the same stretch hold back.
        if (c.turn == Turn::Merge && !v.siren && std::find(reserved_rings_.begin(), reserved_rings_.end(), c.to) != reserved_rings_.end()) continue;
        if (!may_enter(r.i, cid, r.dist)) {
            // Pausing a ring stops everyone, us included (it was tried: a quarter
            // less traffic), so there only the other entries hold back.
            if (v.wait > kStarved && !v.exit_blocked && c.turn != Turn::Merge) reserved_.push_back(cid);
            if (v.wait > kRingTurn && c.turn == Turn::Merge) {
                reserved_rings_.push_back(c.to);
                for (int o : net.junctions[c.junction].connectors)
                    if (net.edges[o].to == c.to && o != cid) reserved_rings_.push_back(net.edges[o].from);
            }
            continue;
        }
        v.grant = cid;
        v.grant_seq = next_grant_++;
        v.wait = 0;
        occupants_[cid].push_back({r.i, v.s - e.length()});
        auto& ap = approaching_[cid];
        ap.erase(std::remove(ap.begin(), ap.end(), r.i), ap.end());
    }
}

// Distance to the line this vehicle must hold at, if it has no grant.
double World::junction_stop_gap(const Vehicle& v, bool& stop, ThreatKind& kind) {
    const Edge& e = net.edges[v.edge];
    stop = false;
    if (e.connector || e.end_junction < 0 || v.grant >= 0 || v.link < 0) return 1e9;
    const Edge& c = net.edges[e.links[v.link].to];
    if (!c.connector) return 1e9;
    const double front = v.s + v.half_length();
    double line = v.cls == VehicleClass::Motorbike ? e.stop_line_bike : e.stop_line;
    if (front > line + kStopAhead) line = e.length() - 0.1;  // past it already: hold at the edge of the box
    stop = true;
    kind = ThreatKind::Yield;
    const int sig = net.junctions[c.junction].signal;
    if (sig >= 0 && c.signal_group >= 0 && net.signals[sig].light(c.signal_group) != Light::Green) kind = ThreatKind::Signal;
    return line - front;
}

// Inside the box: hold short of a shared stretch until earlier grants are through.
double World::box_yield_gap(int i) const {
    const Vehicle& v = vehicles_[i];
    if (v.grant < 0 && !net.edges[v.edge].connector) return 1e9;
    const Edge& at = net.edges[v.edge];
    const int cid = at.connector ? at.id : v.grant;
    if (!at.connector && at.id != net.edges[cid].from) return 1e9;
    const Edge& c = net.edges[cid];
    const double front = (at.connector ? v.s : v.s - at.length()) + v.half_length();
    double best = 1e9;
    for (const Conflict& k : c.conflicts) {
        if (front > k.s0 - 0.2) continue;  // already in it: finish
        const double t_in = travel_time(k.s0 - front, v.v, v.spec->a_max, 14);
        for (const Occupant& q : occupants_[k.other]) {
            const Vehicle& w = vehicles_[q.veh];
            if (w.grant_seq >= v.grant_seq || w.immobile()) continue;
            if (q.s - w.half_length() > k.o1 + 0.2) continue;
            if (side_by_side(v, c, w, net.edges[k.other])) continue;
            const double w_out = travel_time(k.o1 - q.s + w.half_length(), std::max(w.v, 0.4), w.spec->a_max * 0.5, 9);
            if (t_in < w_out + 0.3) best = std::min(best, std::max(0.0, k.s0 - front - 0.7));
        }
    }
    return best;
}

}  // namespace sim
