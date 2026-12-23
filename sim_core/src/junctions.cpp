// Who may enter a junction, and in what order.
//
// A vehicle needs a grant to pass the stop line. A grant is refused while
//   - the signal is against it,
//   - its time in any shared stretch would overlap that of a vehicle already
//     granted,
//   - higher-priority traffic would arrive first,
//   - there is no room to leave on the far side.
// Grants are numbered. Inside the box the higher number waits for the lower, so
// "waits for" can never form a ring. Roundabouts have rules of their own: see
// circles.cpp.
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
constexpr double kSwapTurns = 4.0;    // s in each other's way
constexpr double kAskAgain = 1.0;    // s before somebody whose turn was of no use asks for another
constexpr double kStopAhead = 0.25;  // m of slack when checking "is it past the line"
constexpr double kLongQueue = 30.0;  // s of standing in a queue that everybody has to put up with
constexpr double kStands = 1.0;      // m/s below which somebody is standing, or about to
constexpr double kEdge = 30.0;       // s at the edge of a ring after which smaller gaps will do
constexpr double kBrief = 40.0;      // m of street between two junctions below which whoever drives in may have to stop in it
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
            // At the edge of a ring nobody pushes in at first, or those who go round
            // would have to brake all the time. But nobody waits there for ever.
            if (v.v < kStands && entering(e) && v.s + v.half_length() < e.ring_from && (v.at_edge += kDt) > kEdge) v.wait += kDt;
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
        if (v.v < kStands && e.circle < 0) v.stood += kDt;
        if (v.grant < 0 && v.link >= 0 && e.end_junction >= 0) {
            const int c = e.links[v.link].to;
            if (net.edges[c].connector) approaching_[c].push_back(i);
        }
    }
    update_circles();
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

// A street so short that a few vehicles fill it from one junction to the next.
bool World::brief(const Edge& street) const { return street.end_junction >= 0 && street.length() < kBrief; }

// Where across the street at its end path c brings v out.
double World::arrives(const Vehicle& v, const Edge& c) const {
    double d = v.d;
    if (v.edge == c.to) return d;
    if (v.edge == c.from) for (const Link& l : net.edges[c.from].links) if (l.to == c.id) d -= l.offset;
    const double room = std::max(0.0, c.width / 2 - v.half_width() - 0.1);
    return std::clamp(d, -room, room) - c.links[0].offset;
}

// Metres of street v takes up in a queue: anything less, and its tail stays in the junction.
double World::needs(const Vehicle& v) const { return v.spec->length + v.spec->gap_long * (1.3 - 0.6 * settings.aggressiveness) + 0.3; }

// Metres left for vehicle i in the street that path c leads to once everybody
// ahead of it has closed up: behind the first one that stands, or at the far end.
// That somebody is moving now does not mean he will be gone, the next light may be
// red. Counts the strip where it will arrive, and those who are on their way there
// already. 1e9: nobody is in the way. `whom`: somebody whose turn it is and who
// waits for us to go.
double World::room_in(int i, const Edge& c, uint32_t* whom) const {
    const Vehicle& v = vehicles_[i];
    const Edge& out = net.edges[c.to];
    const double at = arrives(v, c), half = v.half_width() + (v.spec->length > 7 ? 1.2 : 0.5);  // long vehicles swing wide
    const double across = std::min(2 * half, out.width);  // no two cars side by side in one lane
    const auto takes = [&](const Vehicle& w) { return (w.spec->length + w.spec->gap_long) * std::min(1.0, (w.spec->width + 0.6) / across); };
    const auto held = [&](const Vehicle& w) {
        if (w.threat.kind != ThreatKind::Vehicle || w.threat.body < 0 || w.threat.body >= static_cast<int>(vehicles_.size())) return false;
        const Vehicle& u = vehicles_[w.threat.body];
        return u.id == w.threat.id && u.v < kStands;
    };
    // Whoever has been let through at the far end is as good as gone, unless somebody
    // stands in the way there. Not so in a short street with a light at the end: the
    // next amber may take that turn back.
    // (Coming off a ring that would be too careful.)
    const bool strict = brief(out) && net.junctions[out.end_junction].signal >= 0 && net.edges[c.from].circle < 0;
    double stander = 1e9;  // where the first one that stands is
    for (int j : on_edge_[out.id]) {
        const Vehicle& w = vehicles_[j];
        if (j != i && w.v < kStands && std::abs(w.d - at) <= half + w.half_width()) stander = std::min(stander, w.s);
    }
    double room = out.end_junction >= 0 ? out.length() : 1e9, taken = 0;
    for (int j : on_edge_[out.id]) {
        const Vehicle& w = vehicles_[j];
        if (j == i || w.s > stander || std::abs(w.d - at) > half + w.half_width()) continue;
        if (w.v < kStands) { room = std::min(room, w.s - w.half_length()); continue; }
        if (w.grant >= 0 && net.edges[w.grant].from == out.id && !strict && !held(w)) continue;  // let through at the far end
        taken += takes(w);
    }
    for (int o : net.junctions[c.junction].connectors) {
        const Edge& p = net.edges[o];
        if (p.to != c.to) continue;
        for (const Occupant& q : occupants_[o]) {
            const Vehicle& w = vehicles_[q.veh];
            if (q.veh == i || q.s >= p.length() || std::abs(arrives(w, p) - at) > half + w.half_width()) continue;
            if (whom && w.v < 0.3 && w.threat.kind == ThreatKind::Vehicle && w.threat.id == v.id) *whom = w.id;
            taken += takes(w);
        }
    }
    return stander > 1e8 && taken == 0 ? 1e9 : room - taken - c.mouth;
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

    // ---- room to leave
    // Whoever has waited longest gets the next room there is, be it a bus that
    // needs more of it than the others.
    const double room = room_in(i, c, &v.waiting_for);
    if (!v.siren && !v.in_the_way)
        for (const Place& p : promised_)
            if (p.street == c.to && std::abs(p.d - arrives(v, c)) < p.half + v.half_width()) { v.exit_blocked = true; return false; }
    if (room < needs(v)) {
        v.exit_blocked = true;
        return v.assist > 0 && room > 1.0 && !joins_queue(c) && !brief(net.edges[c.to]);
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
            if (theirs <= mine || w.immobile() || w.exit_blocked) continue;
            const Edge& from = net.edges[o.from];
            if (o.signal_group >= 0 && !w.siren && net.junctions[o.junction].signal >= 0 &&
                net.signals[net.junctions[o.junction].signal].light(o.signal_group) != Light::Green) continue;
            // They hold no grant, so they are going to stop at their line anyway,
            // and once we are starved they are being held there for us.
            if (v.wait > kStarved && !w.siren) continue;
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
    // Whose turn it is cannot go because of somebody who waits for them to go: then
    // the two swap turns.
    for (Vehicle& v : vehicles_) {
        if (v.grant < 0 || v.v > 0.3 || v.stuck_time < kSwapTurns || net.edges[v.edge].connector || v.threat.kind != ThreatKind::Vehicle) continue;
        Vehicle& w = vehicles_[v.threat.body];
        const int j = net.edges[v.edge].end_junction;
        if (w.grant >= 0 || w.v > 0.3 || net.edges[w.edge].end_junction != j) continue;
        if (w.waiting_for == v.id) v.grant = -1;
        // Somebody at the line of another approach, where our path cuts close: he goes first.
        if (w.edge != v.edge && net.junctions[j].signal < 0) { v.grant = -1; w.in_the_way = true; }
    }
    for (int i = 0; i < static_cast<int>(vehicles_.size()); ++i) {
        Vehicle& v = vehicles_[i];
        const Edge& e = net.edges[v.edge];
        if (e.connector || e.end_junction < 0 || v.link < 0) continue;
        const int cid = e.links[v.link].to;
        const Edge& c = net.edges[cid];
        if (!c.connector || v.immobile()) continue;
        if (e.circle >= 0) { go_round(i); continue; }
        const double front = v.s + v.half_length();
        const double dist = e.length() - front;
        const int sig = net.junctions[c.junction].signal;

        // Behind someone who has not been let in, a grant would be useless to us
        // and would hold up everybody it conflicts with.
        Vehicle* ahead = nullptr;
        if (v.threat.kind == ThreatKind::Vehicle && v.threat.gap < dist && v.v < 3.0) {
            Vehicle* w = v.threat.body >= 0 && v.threat.body < static_cast<int>(vehicles_.size()) ? &vehicles_[v.threat.body] : nullptr;
            if (w && w->id == v.threat.id && w->edge == v.edge && w->grant < 0 && w->v < 1.0) {
                ahead = w;
                v.behind = w->id;
                v.ask_again = time_ + kAskAgain;
            }
        }
        // Without a grant it is the line that stops us and no longer whoever stands
        // beyond it. Asking again at once would take the turn from everybody else
        // every other tick.
        if (!ahead && v.behind) {
            if (time_ < v.ask_again)
                for (int j : on_edge_[e.id])
                    if (vehicles_[j].id == v.behind && vehicles_[j].grant < 0 && vehicles_[j].v < 1.0) ahead = &vehicles_[j];
            if (!ahead) v.behind = 0;
        }
        const bool stuck_behind = ahead != nullptr;
        if (stuck_behind) {
            v.grant = -1;
            // A rider who filters to the front speaks for the queue behind, or
            // each new one would start the approach's waiting time from zero.
            if (ahead->link == v.link) ahead->wait = std::max(ahead->wait, v.wait);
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
        // Without lights, whoever has queued for long goes first, not whoever has been
        // at the front for longest. At a light that would put those who turn left
        // before the oncoming traffic they have to let by.
        const double waited = v.wait + (sig < 0 ? std::max(0.0, v.stood - kLongQueue) : 0.0);
        if (dist < ask && !stuck_behind) req.push_back({i, v.in_the_way ? 1 << 20 : static_cast<int>(waited * 2), dist});
        if (v.v < 1.0 && dist < std::max(15.0, back + 8.0)) v.wait += kDt;
    }
    std::sort(req.begin(), req.end(), [](const Request& a, const Request& b) {
        if (a.turn != b.turn) return a.turn > b.turn;
        return a.dist != b.dist ? a.dist < b.dist : a.i < b.i;
    });
    reserved_.clear();
    promised_.clear();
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
        const bool ring = entering(c);
        if (!(ring ? may_join(r.i, cid, r.dist) : may_enter(r.i, cid, r.dist))) {
            if (v.wait > kStarved && !ring) {
                if (!v.exit_blocked) reserved_.push_back(cid);
                else promised_.push_back({c.to, arrives(v, c), v.half_width()});
            }
            continue;
        }
        v.grant = cid;
        v.grant_seq = next_grant_++;
        if (!ring) v.wait = 0;  // the wait for a gap goes on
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
    else if (e.circle >= 0 && !v.lets_pass && std::any_of(e.links.begin(), e.links.end(), [&](const Link& l) { return net.edges[l.to].circle >= 0; })) stop = false;  // the ring does not wait
    if (!stop) return 1e9;
    return line - front;
}

// Inside the box: hold short of a shared stretch until earlier grants are through.
double World::box_yield_gap(int i, uint32_t* whom) const {
    const Vehicle& v = vehicles_[i];
    if (v.grant < 0 && !net.edges[v.edge].connector) return 1e9;
    const Edge& at = net.edges[v.edge];
    const int cid = at.connector ? at.id : v.grant;
    if (!at.connector && at.id != net.edges[cid].from) return 1e9;
    const Edge& c = net.edges[cid];
    const double front = (at.connector ? v.s : v.s - at.length()) + v.half_length();
    if (net.edges[c.from].circle >= 0) return 1e9;
    if (entering(c)) return ring_hold(i, cid, front, whom);
    if (v.assist > 0) return 1e9;
    double best = 1e9;
    for (const Conflict& k : c.conflicts) {
        if (front > k.s0 - 0.2) continue;  // already in it: finish
        const double t_in = travel_time(k.s0 - front, v.v, v.spec->a_max, 14);
        for (const Occupant& q : occupants_[k.other]) {
            const Vehicle& w = vehicles_[q.veh];
            if (w.grant_seq >= v.grant_seq || w.immobile()) continue;
            if (q.s - w.half_length() > k.o1 + 0.2) continue;
            const double w_out = travel_time(k.o1 - q.s + w.half_length(), std::max(w.v, 0.4), w.spec->a_max * 0.5, 9);
            const double hold = std::max(0.0, k.s0 - front - 0.7);
            if (t_in >= w_out + 0.3 || hold >= best) continue;
            best = hold;
            if (whom) *whom = w.id;
        }
    }
    return best;
}

}  // namespace sim
