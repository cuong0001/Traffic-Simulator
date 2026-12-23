// Roundabouts: who goes first when vehicles from every arm want to pass through
// the same circle.
//
// A ring jams for one reason: somebody on it stands still, so the one behind
// stands still, and so on all the way round until the first is waiting for
// itself. Every rule here keeps that chain from closing:
//
//   1. The ring never waits for anybody who wants to get in.
//   2. A ring has a limited number of places. They are handed out at the entries,
//      longest wait first, so there is always slack to move into.
//   3. Entering takes a gap in the strip that is needed, not the whole ring, and
//      whoever has waited for long makes do with a smaller one.
//   4. Whoever cannot get out, because the exit is full or somebody is alongside,
//      goes round again instead of stopping. There is always a legal move. Before
//      that, a few seconds of easing off may be enough to slip in behind.
//      If it is the street beyond that is jammed, another way out will do.
//   5. Nobody enters a stretch that others cross unless they can leave it again.
//      The same goes for the junction before: a queue for the ring never stands in
//      the way of those who come off it.
#include "sim_core/world.hpp"

namespace sim {

namespace {
constexpr double kFull = 0.28;      // share of the ring's area that may be taken
constexpr double kBack = 1.4;       // m short of the ring to wait, so that nobody has to swerve
constexpr double kNextInLine = 6;   // s of waiting after which the next free places are kept for you
constexpr int kOtherWay = 2;        // times in front of a jammed exit after which another one will do
constexpr double kLinger = 3;       // s to hold back at the way out for somebody who is moving off
constexpr double kSettle = 8;       // m side by side in which two can still agree on who goes first
constexpr double kPatience = 15;    // s of waiting over which the gap that will do gets smaller

// m2 of ring that a vehicle takes up.
double place_for(const Vehicle& v) { return (v.spec->length + 1.0) * (v.spec->width + 0.5); }

// Speed after `dist` metres, accelerating from v at a up to vmax.
double speed_after(double dist, double v, double a, double vmax) { return std::min(vmax, std::sqrt(v * v + 2 * a * std::max(0.0, dist))); }
double time_to(double dist, double v, double a, double vmax) {
    if (dist <= 0) return 0;
    v = std::min(v, vmax);
    const double full = (vmax * vmax - v * v) / (2 * a);
    if (dist > full) return (vmax - v) / a + (dist - full) / vmax;
    return (std::sqrt(v * v + 2 * a * dist) - v) / a;
}
}  // namespace

// The rings of the network, each with the paths that keep it going round.
void Network::find_circles() {
    circles.clear();
    for (Edge& e : edges) e.circle = -1;
    for (Junction& j : junctions) j.circle = -1;
    for (const Edge& start : edges) {
        if (!start.ring || start.connector || start.circle >= 0) continue;
        const int id = static_cast<int>(circles.size());
        Circle c;
        std::vector<int> open{start.id};
        edges[start.id].circle = id;
        while (!open.empty()) {
            const Edge& e = edges[open.back()];
            open.pop_back();
            c.length += e.length();
            c.area += e.length() * e.width;
            const auto visit = [&](int o) { if (edges[o].circle < 0) { edges[o].circle = id; open.push_back(o); } };
            if (e.connector) { visit(e.from); visit(e.to); continue; }
            for (int j : {e.start_junction, e.end_junction}) {
                if (j < 0) continue;
                if (junctions[j].roundabout) junctions[j].circle = id;
                for (int p : junctions[j].connectors)
                    if ((edges[p].from == e.id || edges[p].to == e.id) && edges[edges[p].from].ring && edges[edges[p].to].ring) visit(p);
            }
        }
        circles.push_back(c);
    }
    // From where on somebody who enters is part of the traffic that goes round.
    for (Edge& e : edges) {
        e.ring_from = 0;
        if (!e.connector || edges[e.from].circle >= 0 || junctions[e.junction].circle < 0) continue;
        e.ring_from = e.length();
        for (const Conflict& k : e.conflicts) if (edges[edges[k.other].from].circle >= 0) e.ring_from = std::min(e.ring_from, k.s0);
    }
    // And how far somebody who leaves has company from those who go on round.
    for (Edge& e : edges) {
        e.along_ring = e.circle >= 0 ? 1e9 : 0;
        if (!e.connector || e.circle >= 0 || edges[e.from].circle < 0) continue;
        const auto offset_to = [&](int c) { for (const Link& l : edges[e.from].links) if (l.to == c) return l.offset; return 0.0; };
        for (const Link& l : edges[e.from].links) {
            const Edge& on = edges[l.to];
            if (on.circle < 0) continue;
            const double apart = offset_to(e.id) - l.offset;
            double s = 0;
            for (; s < std::min(e.length(), on.length()); s += 1) {
                const Frame r = on.spine.frame(s, 0);
                if (std::abs((e.spine.frame(s, 0).p - r.p).dot(r.u.right()) - apart) > 1.0) break;
            }
            e.along_ring = s;
        }
        // A street that turns off at a slant begins beside the ring, not behind it.
        const Edge& out = edges[e.to];
        e.mouth = 0;
        const auto on_ring = [&](Vec2 p) {
            for (const Edge& r : edges) {
                if (r.circle != edges[e.from].circle) continue;
                const Vec2 at = r.spine.project(p);
                if (std::abs(at.y) < r.width / 2 - 0.3 && (r.spine.frame(at.x, at.y).p - p).norm() < 0.5) return true;
            }
            return false;
        };
        for (double s = std::min(10.0, out.length() / 2); s > 0 && e.mouth == 0; s -= 0.5)
            for (double d : {-out.width / 2 + 0.5, out.width / 2 - 0.5}) if (on_ring(out.spine.frame(s, d).p)) e.mouth = s;
    }
}

void World::update_circles() {
    taken_.assign(net.circles.size(), 0.0);
    kept_.assign(net.circles.size(), 0);
    for (Vehicle& v : vehicles_) {
        const Edge& e = net.edges[v.edge];
        const int path = e.connector ? e.id : v.grant;
        const int c = e.circle >= 0 ? e.circle : (path >= 0 && entering(net.edges[path]) ? net.junctions[net.edges[path].junction].circle : -1);
        if (c >= 0) taken_[c] += place_for(v);
        if (e.circle >= 0) v.wait = v.stood = v.at_edge = 0;
        else { v.lingered = 0; if (!e.connector) v.missed = 0; }
        v.lets_pass = false;
    }
}

// Entering a ring puts you beside, not in front of, somebody on an inner line.
// True when v, on its way in along c, stays clear of w on the outside.
bool World::stays_outside(const Vehicle& v, const Edge& c, const Vehicle& w, const Edge& o) const {
    if (c.to != o.to) return false;
    const auto lane = [&](const Vehicle& q, const Edge& path) {
        double d = q.d;
        if (q.edge == path.from && q.link >= 0) d -= net.edges[path.from].links[q.link].offset;
        return q.edge == path.to ? d : d - path.links[0].offset;
    };
    const double heavy = std::max(v.spec->length, w.spec->length) > 7 ? 0.5 : 0.0;
    return lane(v, c) - lane(w, o) > v.half_width() + w.half_width() + 0.7 + heavy;
}

bool World::ring_full(int circle) const { return circle >= 0 && circle < static_cast<int>(taken_.size()) && taken_[circle] > kFull * net.circles[circle].area; }

// Is this a path from an arm onto (or straight across) a ring?
bool World::entering(const Edge& c) const {
    return c.connector && net.junctions[c.junction].circle >= 0 && net.edges[c.from].circle < 0;
}

// Is there room for vehicle i in the street that this path leads to?
bool World::room_beyond(int i, const Edge& c) const { return room_in(i, c) >= needs(vehicles_[i]); }

// Does this path lead into a street where vehicles queue for a ring?
bool World::joins_queue(const Edge& c) const {
    const Edge& to = net.edges[c.to];
    return to.circle < 0 && to.end_junction >= 0 && net.junctions[to.end_junction].circle >= 0;
}

// The street behind this exit is jammed: go somewhere that is reached another way.
void World::other_way_out(Vehicle& v, int from, int jammed) {
    for (int k = 0; k < 8; ++k) {
        const int dest = pick_dest(from, {}, v.heavy());
        int e = from;
        for (int hop = 0; dest >= 0 && hop < 100 && net.edges[e].circle >= 0; ++hop) {
            const int l = net.next_link(e, dest, v.heavy());
            if (l < 0) break;
            e = net.edges[e].links[l].to;
        }
        if (net.edges[e].circle >= 0 || net.edges[e].to == jammed) continue;
        v.dest = dest;
        return;
    }
}

// v wants to leave and w, on its outside, stays on the ring. Whose nose is ahead
// goes first and the other one eases off. But whoever has had to go round before
// is always let out, so nobody circles for ever.
void World::sort_out(Vehicle& v, Vehicle& w, bool ahead) const {
    if (v.missed != w.missed && v.missed) ahead = v.missed > w.missed;
    Vehicle &back = ahead ? w : v, &lead = ahead ? v : w;
    back.match_speed = std::min(back.match_speed, std::max(v.missed ? 1.5 : 3.0, lead.v - 1.5));
}

// Is somebody who is entering in the middle of crossing this way out?
bool World::exit_crossed(int i, const Edge& c, double dist) const {
    const Vehicle& v = vehicles_[i];
    for (const Conflict& k : c.conflicts) {
        const Edge& o = net.edges[k.other];
        if (net.edges[o.from].circle >= 0) continue;
        for (const Occupant& q : occupants_[o.id]) {
            const Vehicle& w = vehicles_[q.veh];
            const double nose = q.s + w.half_length();
            const bool started = nose > o.ring_from - 0.2 || (nose > o.ring_from - kBack - 0.5 && w.v > 0.3 && w.threat.kind != ThreatKind::Yield);
            if (!started || q.s - w.half_length() > k.o1) continue;
            // With some way to go yet, easing off does it.
            const double left = k.o1 - q.s + w.half_length(), clear = w.v > 0.5 ? time_to(left, w.v, w.spec->a_max * 0.5, connector_speed(w, o)) : left / 0.5;
            if (clear > (dist + k.s0) / std::clamp(v.v, 1.0, 3.0)) return true;
        }
    }
    return false;
}

// On the ring: leave if that is possible, otherwise go on round.
void World::go_round(int i) {
    Vehicle& v = vehicles_[i];
    const Edge& e = net.edges[v.edge];
    const double dist = e.length() - v.s - v.half_length();
    const double braking = v.v * v.v / (2 * comfort_brake(v));
    const int to = e.links[v.link].to;
    const Edge& c = net.edges[to];
    const bool lit = net.junctions[c.junction].signal >= 0 && c.signal_group >= 0;
    if (lit && !v.siren && dist > 0.7) {
        const Light l = net.signals[net.junctions[c.junction].signal].light(c.signal_group);
        if (l != Light::Green && (l == Light::Red || braking < dist)) { v.grant = -1; return; }
    }
    if (dist > braking * 1.15 + v.v * 0.8 + 9) return;
    const bool last_chance = dist < 0.15 * v.v + 0.8;  // going on round is always possible, so there is no need to brake
    if (v.grant >= 0 && (last_chance || net.edges[v.grant].circle >= 0)) return;
    if (c.circle < 0) {
        const double off = std::abs(v.d - e.links[v.link].offset) - (c.width / 2 - v.half_width());
        const int beside = hooked_by(i, to, dist);
        // Side by side with somebody who stays on: whose nose is ahead goes first,
        // the other one eases off to make room.
        if (beside >= 0) {
            Vehicle& w = vehicles_[beside];
            sort_out(v, w, w.edge == v.edge && w.s + w.half_length() < v.s + v.half_length());
        }
        if (off > 0.7 && v.missed) v.match_speed = std::min(v.match_speed, 4.0);  // this time without fail
        const bool possible = net.enterable(to) && (v.siren || room_beyond(i, c)), lined_up = off <= 0.7, crossed = exit_crossed(i, c, dist);
        const bool out = possible && lined_up && (beside < 0 || c.along_ring > kSettle) && !crossed;
        if (!out) {
            v.grant = -1;
            // Those in the way are moving on: slip in behind them. But not for
            // long, or the ring would come to a stand.
            if (possible && off <= 1.5 && v.lingered < kLinger && (beside < 0 || vehicles_[beside].v > 0.5)) {
                v.lets_pass = true;
                if (v.v < 1.5) v.lingered += kDt;
                if (dist > 0.05) return;
            }
            if (!last_chance) return;
            for (std::size_t k = 0; k < e.links.size(); ++k)
                if (net.edges[e.links[k].to].circle >= 0 && net.enterable(e.links[k].to)) {
                    v.link = static_cast<int>(k);
                    v.lingered = 0;
                    ++v.missed;
                    ++stats_.laps;
                    if (v.missed >= kOtherWay && v.after < 0 && !v.rescue() && !room_beyond(i, c)) other_way_out(v, net.edges[e.links[k].to].to, c.to);
                    break;
                }
            if (e.links[v.link].to == to) return;  // the ring ends here: wait at the line
        }
    }
    v.grant = e.links[v.link].to;
    v.grant_seq = next_grant_++;
}

// Would vehicle i, whose nose is `front` metres along path c, get in the way of
// somebody on the ring if it went on into the shared stretch k?
uint32_t World::gap_blocked_by(int i, const Edge& c, const Conflict& k, double front) const {
    const Vehicle& v = vehicles_[i];
    const Edge &o = net.edges[k.other], &from = net.edges[o.from];
    const double push = v.siren ? 1.0 : std::clamp((v.wait - 1.0) / kPatience, 0.0, 1.0);
    const double nerve = 1.3 - 0.6 * settings.aggressiveness;
    const double headway = v.spec->headway * nerve * lerp(0.6, 0.3, push), least = nerve * lerp(1.0, 0.4, push), brake = lerp(2.2, 2.5, push);
    const double a = v.spec->a_max * 0.75, vt = connector_speed(v, c);
    const double t_in = time_to(k.s0 - front, v.v, a, vt), v_in = speed_after(k.s0 - front, v.v, a, vt);
    // Paths that end at the same place, or that cross at a slant: for a while both
    // go the same way, so one simply falls in behind the other.
    const bool same_end = c.to == o.to;
    const bool joins = same_end || c.spine.frame((k.s0 + k.s1) / 2, 0).u.dot(o.spine.frame((k.o0 + k.o1) / 2, 0).u) > 0.6;
    const double at = same_end ? std::clamp(k.s0 + o.length() - c.length(), k.o0, k.o1) : (k.o0 + k.o1) / 2;  // where on their path we come in
    const auto clear = [&](const Vehicle& w, double s) {
        const double nose = s + w.half_length(), tail = s - w.half_length();
        if (w.immobile() && tail < at) return true;  // it is not coming
        if (stays_outside(v, c, w, o)) return true;
        if (joins) {
            if (tail > at + 0.3) return true;
            const double gap = at - nose - w.v * t_in;
            if (gap < 0) return -gap > w.spec->length + 0.5 && w.v > 1.0;  // through before we get there
            return gap > least + headway * w.v + std::max(0.0, w.v * w.v - v_in * v_in) / (2 * brake);
        }
        if (tail > k.o1) return true;
        // Starved: go ahead of those who can still decide to stay on the ring.
        if (push >= 1 && s < 0 && -s - w.half_length() > w.v * w.v / (2 * comfort_brake(w)) + 0.6 * w.v + 2) return true;
        const double t_out = time_to(k.s1 + v.spec->length - front, v.v, a, vt), pace = std::max(w.v, 0.6);
        if ((k.o1 - tail) / pace + 0.2 < t_in) return true;
        return time_to(k.o0 - nose, w.v, w.spec->a_max * 0.6, connector_speed(w, o)) > t_out + headway;
    };
    if (from.circle < 0) {
        // Others who are entering. Those who are on the ring by now count as ring
        // traffic. Of two who are still coming, the one with the earlier turn goes
        // first, unless it has stopped to wait for a gap itself.
        for (const Occupant& q : occupants_[o.id]) {
            const Vehicle& w = vehicles_[q.veh];
            if (q.veh == i) continue;
            if (q.s + w.half_length() < o.ring_from - 0.2 && (w.v < 0.8 || (v.grant >= 0 && w.grant_seq > v.grant_seq))) continue;
            if (!clear(w, q.s)) return w.id;
        }
        return 0;
    }
    for (const Occupant& q : occupants_[o.id])
        if (q.veh != i && !clear(vehicles_[q.veh], q.s)) return vehicles_[q.veh].id;
    for (int j : approaching_[o.id])
        if (!clear(vehicles_[j], vehicles_[j].s - from.length())) return vehicles_[j].id;
    // One arc further back: a ring's streets are short.
    for (int p : from.incoming) {
        if (net.edges[p].circle < 0) continue;
        for (const Occupant& q : occupants_[p]) {
            const Vehicle& w = vehicles_[q.veh];
            if (q.s >= net.edges[p].length()) continue;
            const int l = w.dest >= 0 ? net.next_link(from.id, w.dest, w.heavy()) : 0;
            if (l >= 0 && from.links[l].to == o.id && !clear(w, q.s - net.edges[p].length() - from.length())) return w.id;
        }
    }
    return 0;
}

// Entering a ring: metres from the nose to where vehicle i has to hold on path c,
// or 1e9 when it may go on. Waits only where it is in nobody's way.
double World::ring_hold(int i, int cid, double front, uint32_t* whom) const {
    const Vehicle& v = vehicles_[i];
    const Edge& c = net.edges[cid];
    double hold = 1e9;
    for (const Conflict& k : c.conflicts) {
        if (front > k.s0 - 0.2 || k.s0 - kBack >= hold) continue;  // already in it: finish
        if (k.s0 > c.ring_from && net.edges[net.edges[k.other].from].circle < 0) continue;  // by then they wait for us
        const uint32_t by = gap_blocked_by(i, c, k, front);
        if (!by) continue;
        hold = k.s0 - kBack;
        if (whom) *whom = by;
    }
    if (hold > 1e8) return hold;
    // Half-way across is no place to change one's mind: the others see us and brake.
    for (const Conflict& k : c.conflicts)
        if (front > k.s0 - 0.2 && front - v.spec->length < k.s1 && k.s1 > hold - v.spec->length - 0.3) return 1e9;
    for (bool again = true; again;) {
        again = false;
        for (const Conflict& k : c.conflicts) {
            if (front > k.s0 - 0.2 || k.s0 - kBack >= hold || k.s1 < hold - v.spec->length - 0.3) continue;
            hold = k.s0 - kBack;  // our tail would stand in this one
            again = true;
        }
    }
    return std::max(0.0, hold - front);
}

// At an entry: is it this vehicle's turn?
bool World::may_join(int i, int cid, double dist) {
    Vehicle& v = vehicles_[i];
    const Edge& c = net.edges[cid];
    const int circle = net.junctions[c.junction].circle;
    v.exit_blocked = false;
    v.waiting_for = 0;
    if (v.wait < 8 && !v.siren && !v.in_the_way)
        if (const int w = hooked_by(i, cid, dist); w >= 0) { v.waiting_for = vehicles_[w].id; return false; }
    const double mine = place_for(v);
    if (!v.siren && (kept_[circle] || (taken_[circle] > 0 && taken_[circle] + mine > kFull * net.circles[circle].area))) {
        // Requests come longest wait first. If the first in line needs more room
        // than there is, the others leave it to fill up for him.
        if (v.wait > kNextInLine) kept_[circle] = 1;
        v.exit_blocked = true;
        return false;
    }
    if (net.edges[c.to].circle < 0 && !room_beyond(i, c)) { v.exit_blocked = true; return false; }
    // Past the line only to go on, or to wait where there is a place to wait.
    uint32_t whom = 0;
    if (ring_hold(i, cid, -dist, &whom) < dist + 1.5) { v.waiting_for = whom; return false; }
    taken_[circle] += mine;
    return true;
}

}  // namespace sim
