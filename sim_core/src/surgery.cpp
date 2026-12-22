// Changing the roads while traffic uses them.
//
// Nothing that exists is ever moved or deleted, so no vehicle can find itself on
// a road that is not there. A street that is closed runs empty first: nobody new
// may enter, everybody on it drives on and out. Only when its asphalt is bare does
// the ribbon that runs the other way open. That is what makes a change of
// direction safe with traffic on the road.
#include <utility>

#include "sim_core/wiring.hpp"
#include "sim_core/world.hpp"

namespace sim {

namespace {
constexpr double kShortest = 46.0;  // m of street needed to close a lane and merge in time

std::string named(const Edge& e) { return e.name.empty() ? "a street nearby" : e.name; }

// Where a closed lane begins and ends on a street of this length.
struct Works { double s0, s1, s2, s3; };
Works works_on(const Edge& e, int lanes) {
    const double len = e.length();
    const double lead = std::clamp(0.16 * len, e.start_junction < 0 ? 14.0 : 7.0, 22.0), tail = std::clamp(0.32 * len, 15.0, 34.0);
    const double taper = std::min(11.0 * lanes + 4, (len - lead - tail) * 0.55);
    return {lead, lead + taper, len - tail, len - tail + 3};
}
}  // namespace

// ---------------------------------------------------------------- streets ----

int World::street_of(int edge) const {
    if (edge < 0 || edge >= static_cast<int>(net.edges.size())) return -1;
    const Edge* e = &net.edges[edge];
    if (e->connector) return -1;
    if (e->reversed) e = &net.edges[e->rev];
    return e->twin >= 0 ? std::min(e->id, e->twin) : e->id;
}

RoadState World::road_state(int street) const {
    const auto it = roads_.find(street);
    return it == roads_.end() ? RoadState{} : it->second;
}

int World::reverse_of(int edge) {
    if (net.edges[edge].rev >= 0) return net.edges[edge].rev;
    const std::size_t first = net.edges.size();
    const int id = net.add_reverse(edge);
    network_changed(first);
    // An exit driven the other way is an entrance. It gets what a similar road has.
    const Edge& e = net.edges[id];
    if (e.start_junction < 0) {
        const SpawnZone* like = nullptr;
        double best = 1e9;
        for (const SpawnZone& z : zones_)
            if (z.entrance && std::abs(net.edges[z.edge].rank - e.rank) < best) { best = std::abs(net.edges[z.edge].rank - e.rank); like = &z; }
        if (like) {
            const SpawnZone from = *like;
            add_entrance(id, from.rate / net.edges[from.edge].lanes * e.lanes, from.home, from.dests);
            zones_.back().mix = from.mix;
        }
    }
    return id;
}

// Anybody on it, about to be on it, or with the tail still over its end.
bool World::in_use(int edge) const {
    for (const Vehicle& v : vehicles_) {
        const Edge& e = net.edges[v.edge];
        if (v.edge == edge || (e.connector && (e.to == edge || (e.from == edge && v.s < v.half_length() + 1)))) return true;
        if (v.grant >= 0 && net.edges[v.grant].to == edge && net.edges[v.grant].from == v.edge) return true;
    }
    return false;
}

// After the set of usable edges changed: tables, and everybody whose plan has
// become impossible chooses again. Nobody is moved.
void World::network_changed(std::size_t first) {
    const std::size_t n = net.edges.size();
    on_edge_.resize(n);
    occupants_.resize(n);
    approaching_.resize(n);
    if (first < n)
        for (Obstacle& o : obstacles_) map_obstacle(o, first);
    net.rewire();
    // What stands on asphalt that now runs the other way turns with it.
    const auto turned = [&](int edge) {
        const int r = net.edges[edge].rev;
        return net.edges[edge].flow == Flow::Shut && r >= 0 && net.edges[r].flow == Flow::Open ? r : -1;
    };
    for (SpawnZone& z : zones_)
        if (const int r = turned(z.edge); r >= 0 && !z.entrance) turn_round(z.edge, r, z.edge, z.s0, z.s1, &z.d0, &z.d1);
    for (Magnet& m : magnets_)
        if (const int r = turned(m.edge); r >= 0) {
            turn_round(m.edge, r, m.edge, m.s0, m.s1, nullptr, nullptr);
            std::fill(m.berths.begin(), m.berths.end(), 0u);
            for (Vehicle& v : vehicles_) if (v.magnet == m.id) { v.magnet = 0; v.berth = -1; }
            fit_bay(m);
        }
    set_targets();
    for (Vehicle& v : vehicles_) {
        const Edge& e = net.edges[v.edge];
        if (e.connector || e.links.empty()) continue;                       // chooses when it gets out
        if (v.grant >= 0 && net.edges[v.grant].from == v.edge) continue;    // has been let in already
        const bool fine = v.link >= 0 && net.enterable(e.links[v.link].to) && (v.dest < 0 || net.next_link(v.edge, v.dest, v.heavy()) >= 0);
        if (!fine) choose_link(v);
    }
    ++road_version_;
}

void World::turn_round(int from, int to, int& edge, double& s0, double& s1, double* d0, double* d1) const {
    const double len = net.edges[from].length();
    edge = to;
    s0 = std::exchange(s1, len - s0);
    s0 = len - s0;
    if (d0) { *d0 = -std::exchange(*d1, -*d0); }
}

// "" or the street whose traffic could not get out.
std::string World::no_way_out() const {
    for (int e : net.stranded())
        if (net.edges[e].flow == Flow::Open || in_use(e)) return named(net.edges[e]);
    return "";
}

std::string World::lane_rule(int edge, int kerb, int centre) const {
    const Edge& e = net.edges[edge];
    if (kerb == 0 && centre == 0) return "";
    if (e.lanes < 2) return "It has a single lane. Close the road instead.";
    if (kerb < 0 || centre < 0 || kerb + centre >= e.lanes) return "One lane has to stay open. Close the road instead.";
    if (e.ring) return "Lanes of a roundabout cannot be closed.";
    if (e.length() < kShortest) return "This stretch is too short to merge on.";
    const Works w = works_on(e, std::max(kerb, centre));
    for (double s = w.s0; s < w.s3; s += 2) {
        double lo = -e.width / 2, hi = e.width / 2;
        for (std::size_t i = 1; i < e.built.size(); ++i)
            if (s >= e.built[i - 1].s && s <= e.built[i].s) { lo = std::max(e.built[i - 1].lo, e.built[i].lo); hi = std::min(e.built[i - 1].hi, e.built[i].hi); }
        if (std::min(hi, e.width / 2 - kerb * e.lane_width()) - std::max(lo, -e.width / 2 + centre * e.lane_width()) < 2.9) return "The road is already narrowed there.";
    }
    return "";
}

std::string World::edit_road(int street, const RoadState& want) {
    if (street < 0 || street_of(street) != street) return "That is not a street.";
    const RoadState before = road_state(street);
    if (before == want) return "";
    const std::string no = change_road(street, want);
    if (no.empty()) {
        Edit e;
        e.kind = Edit::OnRoad;
        e.id = street;
        e.road[0] = before;
        e.road[1] = want;
        record(e);
    }
    return no;
}

std::string World::change_road(int street, const RoadState& want) {
    const int ribbon[2] = {street, net.edges[street].twin};
    if (want.flow < RoadState::AsBuilt || want.flow > RoadState::Closed) return "No such direction.";
    for (int k = 0; k < 2; ++k)
        if (ribbon[k] >= 0)
            if (const std::string no = lane_rule(ribbon[k], want.kerb[k], want.centre[k]); !no.empty()) return no;
    if (want.speed && !(want.speed >= 20 / 3.6 - 1e-6 && want.speed <= 90 / 3.6 + 1e-6)) return "The limit has to be between 20 and 90 km/h.";

    const RoadState before = road_state(street);
    if (want.flow != before.flow) {
        // Streets that run into each other without a junction have no other direction to offer.
        const bool one_way = want.flow == RoadState::Against || (want.flow == RoadState::Along && ribbon[1] >= 0);
        for (int r : ribbon)
            if (r >= 0 && one_way && ((net.edges[r].start_junction < 0 && !net.edges[r].incoming.empty()) || (net.edges[r].end_junction < 0 && !net.edges[r].links.empty())))
                return "This road continues without a junction, so its direction cannot be changed.";
        if (net.edges[street].ring && want.flow != RoadState::AsBuilt) return "The direction of a roundabout cannot be changed.";
        // Which ribbons carry traffic afterwards.
        std::vector<int> on, off;
        const auto use = [&](int k, bool as_built) {
            if (ribbon[k] < 0) return;
            const int other = net.edges[ribbon[k]].rev;
            if (as_built) { on.push_back(ribbon[k]); if (other >= 0) off.push_back(other); }
            else { off.push_back(ribbon[k]); if (other >= 0 && net.usable(other)) on.push_back(other); }
        };
        if (want.flow == RoadState::Against) reverse_of(ribbon[0]);
        if (want.flow == RoadState::Along && ribbon[1] >= 0) reverse_of(ribbon[1]);
        if (want.flow == RoadState::Closed) {
            for (int r : ribbon) if (r >= 0) { off.push_back(r); if (net.edges[r].rev >= 0) off.push_back(net.edges[r].rev); }
        } else {
            use(0, want.flow != RoadState::Against);
            use(1, want.flow != RoadState::Along);
        }
        if (on.empty() && want.flow != RoadState::Closed) return "The junctions at its ends do not allow that direction.";

        // Would everybody still get out, both while it runs empty and afterwards?
        std::vector<std::pair<int, Flow>> saved;
        const auto put = [&](int e, Flow f) { saved.push_back({e, net.edges[e].flow}); net.edges[e].flow = f; };
        for (int e : off) if (net.edges[e].flow == Flow::Open) put(e, Flow::Draining);
        std::string bad = no_way_out();
        if (bad.empty()) {
            for (int e : on) if (net.edges[e].flow != Flow::Open) put(e, Flow::Open);
            bad = no_way_out();
        }
        const bool fed = std::any_of(zones_.begin(), zones_.end(), [&](const SpawnZone& z) { return z.entrance && net.edges[z.edge].flow == Flow::Open; });
        const bool had = std::any_of(zones_.begin(), zones_.end(), [&](const SpawnZone& z) { return z.entrance; });
        for (auto it = saved.rbegin(); it != saved.rend(); ++it) net.edges[it->first].flow = it->second;
        if (!bad.empty()) return "Traffic in " + bad + " would have no way out.";
        if (had && !fed) return "No traffic could get in any more.";

        for (int e : off) if (net.edges[e].wanted || net.edges[e].flow != Flow::Shut) { net.edges[e].wanted = false; changing_.push_back(e); }
        for (int e : on) if (!net.edges[e].wanted || net.edges[e].flow != Flow::Open) { net.edges[e].wanted = true; changing_.push_back(e); }
    }

    if (want.speed != before.speed) {
        for (int k : {ribbon[0], ribbon[1], net.edges[street].rev, ribbon[1] >= 0 ? net.edges[ribbon[1]].rev : -1}) {
            if (k < 0) continue;
            Edge& e = net.edges[k];
            const double built = built_speed_.emplace(k, e.speed_limit).first->second;
            e.speed_limit = want.speed ? want.speed : built;
            for (const Edge& c : net.edges)
                if (c.connector && (c.from == k || c.to == k)) net.edges[c.id].speed_limit = std::min(net.edges[c.from].speed_limit, net.edges[c.to].speed_limit);
        }
        net.rewire();
    }
    if (want == RoadState{}) roads_.erase(street);
    else roads_[street] = want;
    lay_out(street);
    update_roads();
    ++road_version_;
    return "";
}

// Limits, cones and barriers for the lanes that are closed. Cones that find no
// room yet wait in works_ until the spot is free.
void World::lay_out(int street) {
    std::erase_if(works_, [&](const Work& w) { return w.street == street; });
    const std::size_t had = obstacles_.size();
    std::erase_if(obstacles_, [&](const Obstacle& o) { return o.work == street; });
    if (obstacles_.size() != had) rebuild_hash();
    const RoadState now = road_state(street);
    const int ribbon[2] = {street, net.edges[street].twin};
    for (int k = 0; k < 2; ++k) {
        if (ribbon[k] < 0) continue;
        const int rev = net.edges[ribbon[k]].rev;
        for (int id : {ribbon[k], rev}) {
            if (id < 0) continue;
            Edge& e = net.edges[id];
            e.limits = e.built;
            e.works = false;
            if (now.flow == RoadState::Closed) {
                if (id != ribbon[k] || e.flow != Flow::Shut) continue;
                for (int l = 0; l < e.lanes; ++l) works_.push_back({street, id, ObstacleKind::Barrier, std::min(4.0, e.length() / 2), e.lane_center(l)});
                continue;
            }
            const int right = e.reversed ? now.centre[k] : now.kerb[k], left = e.reversed ? now.kerb[k] : now.centre[k];
            if (!e.wanted || e.flow != Flow::Open || right + left == 0) continue;
            const Works w = works_on(e, std::max(right, left));
            const double half = e.width / 2, hi = half - right * e.lane_width(), lo = -half + left * e.lane_width();
            // The tighter of what was built and what is closed, at every place where either changes.
            Edge shape;
            shape.width = e.width;
            shape.limits = {{w.s0, -half, half}, {w.s1, lo, hi}, {w.s2, lo, hi}, {w.s3, -half, half}};
            Edge base;
            base.width = e.width;
            base.limits = e.built;
            std::vector<double> at{w.s0, w.s1, w.s2, w.s3};
            for (const LateralLimit& l : e.built) at.push_back(l.s);
            std::sort(at.begin(), at.end());
            e.limits.clear();
            for (double s : at) {
                double l0, h0, l1, h1;
                shape.bounds(s, l0, h0);
                base.bounds(s, l1, h1);
                e.limits.push_back({s, std::max(l0, l1), std::min(h0, h1)});
            }
            e.works = true;
            for (int side : {1, -1}) {
                const int closed = side > 0 ? right : left;
                if (!closed) continue;
                const double edge = side > 0 ? hi : -lo;  // distance of the closed strip from the middle
                const auto cone = [&](double s, double d) { works_.push_back({street, id, ObstacleKind::Cone, s, side * d}); };
                const int steps = std::max(2, static_cast<int>((w.s1 - w.s0) / 4.5));
                for (int i = 0; i <= steps; ++i) cone(lerp(w.s0 + 1.5, w.s1, static_cast<double>(i) / steps), lerp(half - 0.1, edge + 0.4, static_cast<double>(i) / steps));
                for (double s = w.s1 + 8; s < w.s2 + 1; s += 9) cone(s, edge + 0.4);
                for (int l = 0; l < closed; ++l) works_.push_back({street, id, ObstacleKind::Barrier, w.s1 + 3, side * (edge + (l + 0.55) * e.lane_width())});
            }
        }
    }
    place_works();
}

void World::place_works() {
    if (works_.empty()) return;
    std::vector<Work> later;
    for (const Work& w : works_) {
        const Edge& e = net.edges[w.edge];
        const Pose p = e.spine.eval(w.s, w.d);
        // Not under the nose of somebody who could no longer stop.
        const bool sudden = std::any_of(vehicles_.begin(), vehicles_.end(), [&](const Vehicle& v) {
            const double gap = w.s - v.s - v.half_length();
            return v.edge == w.edge && gap > -v.spec->length - 0.5 && gap < v.v * v.v / (2 * comfort_brake(v)) + 1.5 && std::abs(v.d - w.d) < v.half_width() + 1.2;
        });
        const uint32_t id = sudden ? 0 : add_obstacle(w.kind, p.p, p.yaw);
        if (id) obstacles_.back().work = w.street;
        else if (sudden || std::any_of(vehicles_.begin(), vehicles_.end(), [&](const Vehicle& v) { return (v.pose.p - p.p).norm() < 8; })) later.push_back(w);
        // Otherwise something of the player's stands there already: that will do.
    }
    if (later.size() != works_.size()) ++road_version_;
    works_ = std::move(later);
}

// One step for every ribbon that is changing.
void World::update_roads() {
    if (!works_.empty() && stats_.ticks % 20 == 0) place_works();
    if (changing_.empty()) return;
    std::sort(changing_.begin(), changing_.end());
    changing_.erase(std::unique(changing_.begin(), changing_.end()), changing_.end());
    std::vector<int> streets;
    bool changed = false;
    // Closing comes first, so that a ribbon whose place has become free opens at once.
    for (int pass = 0; pass < 2; ++pass)
        for (int id : changing_) {
            Edge& e = net.edges[id];
            const Flow was = e.flow;
            if (pass == 0 && !e.wanted) {
                if (e.flow == Flow::Open) e.flow = Flow::Draining;
                if (e.flow == Flow::Draining && !in_use(id)) e.flow = Flow::Shut;
            } else if (pass == 1 && e.wanted && e.flow != Flow::Open) {
                if (e.rev < 0 || net.edges[e.rev].flow == Flow::Shut) e.flow = Flow::Open;
            }
            if (e.flow != was) { changed = true; streets.push_back(street_of(id)); }
        }
    std::erase_if(changing_, [&](int id) { const Edge& e = net.edges[id]; return e.flow == (e.wanted ? Flow::Open : Flow::Shut); });
    if (!changed) return;
    network_changed(net.edges.size());
    std::sort(streets.begin(), streets.end());
    streets.erase(std::unique(streets.begin(), streets.end()), streets.end());
    std::vector<int> around;
    for (int s : streets) {
        lay_out(s);
        for (int r : {s, net.edges[s].twin}) if (r >= 0) for (int j : {net.edges[r].start_junction, net.edges[r].end_junction}) if (j >= 0) around.push_back(j);
    }
    std::sort(around.begin(), around.end());
    around.erase(std::unique(around.begin(), around.end()), around.end());
    for (int j : around) replan(j);
}

// -------------------------------------------------------------- junctions ----

JunctionState World::junction_state(int junction) const {
    JunctionState s;
    const Junction& j = net.junctions[junction];
    const Signal* sig = j.signal >= 0 ? &net.signals[j.signal] : nullptr;
    s.lights = sig != nullptr;
    if (sig) {
        s.yellow = sig->yellow;
        for (const SignalPhase& p : sig->phases) s.greens.push_back(p.green * sig->time_scale);
    }
    for (int a : j.approaches) if (net.edges[a].yields) s.yields.push_back(a);
    for (int c : j.connectors) if (net.edges[c].banned) s.bans.push_back(c);
    return s;
}

JunctionState World::built_junction(int junction) const {
    const auto it = built_junctions_.find(junction);
    return it == built_junctions_.end() ? junction_state(junction) : it->second;
}

std::string World::edit_junction(int junction, const JunctionState& want) {
    if (junction < 0 || junction >= static_cast<int>(net.junctions.size())) return "That is not a junction.";
    const JunctionState before = junction_state(junction);
    if (before == want) return "";
    const std::string no = change_junction(junction, want);
    if (no.empty()) {
        built_junctions_.emplace(junction, before);
        Edit e;
        e.kind = Edit::OnJunction;
        e.id = junction;
        e.junction[0] = before;
        e.junction[1] = junction_state(junction);  // with the phases that were worked out
        record(e);
    }
    return no;
}

std::string World::change_junction(int junction, const JunctionState& want) {
    Junction& j = net.junctions[junction];
    const auto listed = [](const std::vector<int>& in, const std::vector<int>& all) {
        return std::all_of(in.begin(), in.end(), [&](int x) { return std::find(all.begin(), all.end(), x) != all.end(); });
    };
    if (!listed(want.yields, j.approaches) || !listed(want.bans, j.connectors)) return "That is not part of this junction.";
    if (!(want.yellow >= 2 && want.yellow <= 8)) return "Amber has to last between 2 and 8 s.";
    for (double g : want.greens) if (!(g >= 4 && g <= 120)) return "Green has to last between 4 and 120 s.";

    std::vector<char> banned;
    bool turns = false;
    for (int c : j.connectors) {
        Edge& e = net.edges[c];
        banned.push_back(e.banned);
        e.banned = std::find(want.bans.begin(), want.bans.end(), c) != want.bans.end();
        turns |= e.banned != static_cast<bool>(banned.back());
    }
    const auto undo_bans = [&] { for (std::size_t k = 0; k < j.connectors.size(); ++k) net.edges[j.connectors[k]].banned = banned[k]; };
    if (turns)
        if (const std::string bad = no_way_out(); !bad.empty()) { undo_bans(); return "Traffic in " + bad + " would have no way out."; }

    const bool had = j.signal >= 0;
    if (want.lights && !had) {
        int id = -1;
        for (const Signal& s : net.signals) if (s.junction == junction) id = s.id;  // switched off earlier
        if (id < 0) {
            Signal s;
            if (!plan_phases(net, junction, s)) { undo_bans(); return "No two streams cross here, so lights would have nothing to do."; }
            s.id = id = static_cast<int>(net.signals.size());
            s.junction = junction;
            net.signals.push_back(s);
        }
        j.signal = id;
        net.signals[id].on = true;
        replan(junction, &want);
    } else if (!want.lights && had) {
        net.signals[j.signal].on = false;
        net.signals[j.signal].locked = false;
        j.signal = -1;
    } else if (had) {
        Signal& s = net.signals[j.signal];
        if (turns) replan(junction, &want);
        if (want.greens.size() == s.phases.size()) {
            // Changing the length of a running phase must not cut its amber short.
            const double green = s.phases[s.phase].green * s.time_scale, into = s.t - green;
            for (std::size_t p = 0; p < s.phases.size(); ++p) s.phases[p].green = want.greens[p] / s.time_scale;
            s.yellow = want.yellow;
            const double now = s.phases[s.phase].green * s.time_scale;
            s.t = into < 0 ? std::min(s.t, now) : now + into;
        }
        s.yellow = want.yellow;
    }
    for (int a : j.approaches) net.edges[a].yields = std::find(want.yields.begin(), want.yields.end(), a) != want.yields.end();
    set_priorities(net, junction);
    if (turns) network_changed(net.edges.size());
    ++road_version_;
    return "";
}

// New phases for the streets and turns in use. Vehicles already let in finish;
// grants, not lights, keep the paths apart.
void World::replan(int junction, const JunctionState* want) {
    Junction& j = net.junctions[junction];
    if (j.signal < 0) return;
    Signal& s = net.signals[j.signal];
    for (int c : j.connectors) {
        Edge& e = net.edges[c];
        const auto k = std::find(j.approaches.begin(), j.approaches.end(), e.from) - j.approaches.begin();
        e.signal_group = 2 * static_cast<int>(k) + (e.turn == Turn::Left);
    }
    Signal next = s;
    plan_phases(net, junction, next);
    if (next.phases.empty()) return;  // nobody comes this way at the moment
    const auto greens = [](const Signal& q) { std::vector<double> g; for (const SignalPhase& p : q.phases) g.push_back(p.green * q.time_scale); return g; };
    const std::vector<double> keep = want ? want->greens : greens(s);
    if (keep.size() == next.phases.size()) for (std::size_t p = 0; p < keep.size(); ++p) next.phases[p].green = keep[p] / next.time_scale;
    const bool same = next.phases.size() == s.phases.size() && s.groups == next.groups &&
                      std::equal(s.phases.begin(), s.phases.end(), next.phases.begin(), [](const SignalPhase& a, const SignalPhase& b) { return a.groups == b.groups; });
    if (!same) { next.phase = 0; next.t = 0; next.locked = false; }
    if (want) next.yellow = want->yellow;
    s = next;
    ++road_version_;
}

}  // namespace sim
