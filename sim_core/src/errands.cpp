// Trips with a purpose: places that draw traffic, sirens sent to a spot, and
// routes that follow the congestion.
#include "sim_core/world.hpp"

namespace sim {

namespace {
constexpr double kTaper = 9.0;     // m of lay-by before the first and after the last space
constexpr double kBay = 2.5;       // m, its width
constexpr double kAtScene = 5.0;   // s a siren stands at its destination
}  // namespace

void World::set_targets() {
    std::vector<int> t;
    for (const Magnet& m : magnets_) t.push_back(m.edge);
    for (const Mission& m : missions_) if (m.phase == Mission::EnRoute) t.push_back(m.to);
    std::sort(t.begin(), t.end());
    t.erase(std::unique(t.begin(), t.end()), t.end());
    net.set_targets(std::move(t));
}

// How long each street takes at the moment, smoothed over a few seconds.
void World::update_delays() {
    std::vector<double> sum(net.edges.size(), 0);
    std::vector<int> n(net.edges.size(), 0);
    for (const Vehicle& v : vehicles_) if (!v.immobile() || v.boxed_in) { sum[v.edge] += v.v; ++n[v.edge]; }
    for (Edge& e : net.edges) {
        if (e.connector) continue;
        const double now = n[e.id] >= 2 ? std::min(240.0, e.length() / std::max(0.8, sum[e.id] / n[e.id])) : 0.0;
        e.delay += (now - e.delay) * 0.12;
    }
}

// ---------------------------------------------------------------- places ----

// A lay-by where the kerb has nothing but pavement behind it.
void World::fit_bay(Magnet& m) const {
    const Edge& e = net.edges[m.edge];
    m.bay = kBay;
    for (double s = m.s0 - kTaper; s <= m.s1 + kTaper; s += 2)
        for (double off : {0.5, 1.6, 2.8}) {
            const Pose p = e.spine.eval(s, e.width / 2 + off);
            double at, d;
            const int under = net.locate(p.p, at, d, true);
            if (under >= 0 && std::abs(net.edges[under].spine.eval(at, 0).z - p.z) < kLevelClearance) { m.bay = 0; return; }
        }
}

uint32_t World::add_magnet(int edge, double s0, double s1, const std::string& kind, const std::string& label, double pull, double pause, bool user) {
    if (edge < 0 || edge >= static_cast<int>(net.edges.size()) || net.edges[edge].connector || net.edges[edge].flow != Flow::Open) return 0;
    const Edge& e = net.edges[edge];
    if (e.ring) return 0;
    if (s0 > s1) std::swap(s0, s1);
    // Room to pull in before it and to rejoin before the junction.
    const double first = 11, last = e.length() - 19;
    if (last - first < 7) return 0;
    const double want = std::clamp(s1 - s0, 16.0, 70.0), mid = std::clamp((s0 + s1) / 2, first, last);
    Magnet m;
    m.edge = edge;
    m.s0 = std::clamp(mid - want / 2, first, std::max(first, last - want));
    m.s1 = std::min(m.s0 + want, last);
    m.kind = kind;
    m.label = label;
    m.pull = std::clamp(pull, 0.0, 0.9);
    m.pause = std::clamp(pause, 0.0, 10.0);
    m.id = next_id_++;
    fit_bay(m);
    const int spaces = std::max(1, static_cast<int>((m.s1 - m.s0 - 6) / Magnet::kSpace) + 1);
    m.berths.assign(m.bay > 0 ? spaces : std::min(spaces, 2), 0);  // stopping in the lane itself: keep it short
    put_magnet(m);
    if (user) record(true, m);
    return m.id;
}

void World::put_magnet(Magnet m) {
    std::fill(m.berths.begin(), m.berths.end(), 0u);
    const int other = net.edges[m.edge].rev;
    if (net.edges[m.edge].flow == Flow::Shut && other >= 0 && net.edges[other].flow == Flow::Open) {
        turn_round(m.edge, other, m.edge, m.s0, m.s1, nullptr, nullptr);
        fit_bay(m);
    }
    magnets_.push_back(m);
    set_targets();
    // Some of those already under way hear of it too, or the first visitors
    // would take minutes to arrive.
    for (Vehicle& v : vehicles_)
        if (const Edge& e = net.edges[v.edge]; !e.connector && v.grant < 0 && e.length() - v.s > 40) { attract(v); choose_link(v); }
    ++road_version_;
}

Magnet* World::magnet(uint32_t id) {
    for (Magnet& m : magnets_) if (m.id == id) return &m;
    return nullptr;
}

bool World::drop_magnet(uint32_t id) {
    const auto it = std::find_if(magnets_.begin(), magnets_.end(), [&](const Magnet& m) { return m.id == id; });
    if (it == magnets_.end()) return false;
    magnets_.erase(it);
    for (Vehicle& v : vehicles_) {
        if (v.magnet != id) continue;
        v.magnet = 0;
        v.berth = -1;
        v.dwell = 0;
        if (v.after >= 0) { v.dest = v.after; v.after = -1; }
    }
    set_targets();
    for (Vehicle& v : vehicles_)
        if (const Edge& e = net.edges[v.edge]; !e.connector && !e.links.empty() && v.grant < 0 && net.next_link(v.edge, v.dest, v.heavy()) != v.link) choose_link(v);
    ++road_version_;
    return true;
}

bool World::remove_magnet(uint32_t id) {
    const Magnet* m = magnet(id);
    if (!m) return false;
    const Magnet was = *m;
    drop_magnet(id);
    record(false, was);
    return true;
}

// Decides whether this vehicle is one of those who want to go to a place.
void World::attract(Vehicle& v) {
    if (magnets_.empty() || v.magnet || v.after >= 0 || v.rescue() || v.heavy() || v.dest < 0) return;
    double none = 1, total = 0;
    std::vector<std::pair<const Magnet*, double>> can;
    for (const Magnet& m : magnets_) {
        if (m.pull <= 0) continue;
        if (v.edge == m.edge ? v.s > m.s0 - 30 : net.next_link(v.edge, m.edge) < 0) continue;
        can.push_back({&m, m.pull});
        none *= 1 - m.pull;
        total += m.pull;
    }
    if (can.empty() || rng_.uniform() < none) return;
    double r = rng_.uniform() * total;
    const Magnet* to = can.back().first;
    for (const auto& [m, w] : can) if ((r -= w) < 0) { to = m; break; }
    v.magnet = to->id;
    if (v.edge == to->edge) return;
    if (v.dest != to->edge) {
        v.after = v.dest == to->edge || net.next_link(to->edge, v.dest) >= 0 ? v.dest : pick_dest(to->edge, {}, false);
        v.dest = to->edge;
    }
}

// Metres along this vehicle's route to the start of a street; large when it is
// further than `reach` or not on the way.
double World::way_to(const Vehicle& v, int street, double reach) const {
    int edge = v.edge, link = v.link;
    double way = -v.s;
    while (edge != street) {
        const Edge& e = net.edges[edge];
        way += e.length();
        if (way > reach || link < 0 || link >= static_cast<int>(e.links.size())) return 1e9;
        edge = e.links[link].to;
        link = v.dest >= 0 ? net.next_link(edge, v.dest, v.heavy()) : -1;
    }
    return way;
}

bool World::berth(const Vehicle& v, BusStop& at, double& gap) const {
    if (v.bus_stop >= 0) {
        at = net.bus_stops[v.bus_stop];
        gap = at.s - v.s;
        return at.edge == v.edge;
    }
    if (v.scene >= 0) at = {-1, v.scene, v.scene_s, v.scene_s - 20, v.scene_s + 8, 0, kAtScene};
    else if (v.berth >= 0) {
        const auto m = std::find_if(magnets_.begin(), magnets_.end(), [&](const Magnet& q) { return q.id == v.magnet; });
        if (m == magnets_.end()) return false;
        // It drives past the occupied places before its own and pulls in after them.
        at = {-1, m->edge, m->berth_s(v.berth), m->berth_s(v.berth) - 14, m->s1 + kTaper, m->bay, m->pause};
    } else return false;
    // The street may still be ahead: braking starts before it does.
    gap = way_to(v, at.edge, 60) + at.s;
    return gap < 1e8;
}

double World::lay_by(const Vehicle& v, int edge, double s) const {
    double extra = 0;
    if (v.cls == VehicleClass::Bus)
        for (int b : net.edges[edge].stops) if (s < net.bus_stops[b].bay1) extra += net.bus_stops[b].bay_width;
    for (const Magnet& m : magnets_) if (m.edge == edge && s > m.s0 - kTaper && s < m.s1 + kTaper) extra += m.bay;
    return extra;
}

// Finished, or driven past. The space itself stays taken until it is empty.
void World::leave_berth(Vehicle& v) {
    v.dwell = 0;
    v.berth = -1;
    v.magnet = 0;
}

// --------------------------------------------------------------- errands ----

uint32_t World::dispatch(VehicleClass cls, int from, double s, double d, int to, double to_s, std::string* why) {
    const auto no = [&](const char* text) { if (why) *why = text; return 0u; };
    const int n = static_cast<int>(net.edges.size());
    if (from < 0 || from >= n || net.edges[from].connector || net.edges[from].flow != Flow::Open) return no("The start is not on an open road.");
    if (to < 0 || to >= n || net.edges[to].connector || net.edges[to].flow != Flow::Open) return no("The destination is not on an open road.");
    if (cls != VehicleClass::Emergency && cls != VehicleClass::Police) return no("Only rescue vehicles can be dispatched.");
    const Edge& goal = net.edges[to];
    const bool leaves = goal.links.empty() && to_s > goal.length() - 25;
    to_s = std::clamp(to_s, std::min(10.0, goal.length() / 2), std::max(goal.length() / 2, goal.length() - 12));
    Mission m;
    m.cls = cls;
    m.to = to;
    m.s = to_s;
    m.leaves = leaves;
    missions_.push_back(m);
    set_targets();
    const auto fail = [&](const char* text) { missions_.pop_back(); set_targets(); return no(text); };
    const bool here = from == to && s < to_s - 15;
    if (!here && net.next_link(from, to) < 0) return fail("There is no way from there to the destination.");
    // The nearest free spot to where the player pointed.
    const Edge& e = net.edges[from];
    const double hl = spec_of(cls).length / 2;
    uint32_t id = 0;
    for (int k = 0; k < 40 && !id; ++k) {
        const double at = s + (k % 2 ? 1 : -1) * ((k + 1) / 2) * 3.0;
        if (at < hl + 0.1 || at > e.length() - hl - 0.1 || (here && at > to_s - 15)) continue;
        if (can_drop(cls, from, at, d)) id = drop(cls, from, at, d);
        for (int l = 0; l < e.lanes && !id; ++l) if (can_drop(cls, from, at, e.lane_center(l))) id = drop(cls, from, at, e.lane_center(l));
    }
    if (!id) return fail("That road is full. Choose another place to start.");
    Vehicle& v = vehicles_.back();
    v.magnet = 0;
    v.after = -1;
    if (!leaves) {
        v.scene = to;
        v.scene_s = to_s;
        v.after = here ? -1 : pick_dest(to, {}, false);
    }
    v.dest = here && !leaves ? pick_dest(to, {}, false) : to;
    choose_link(v);
    Mission& mine = missions_.back();
    mine.vehicle = id;
    update_errands();
    mine.total = mine.distance;
    return id;
}

bool World::cancel_mission(uint32_t vehicle) {
    for (Mission& m : missions_) {
        if (m.vehicle != vehicle || m.phase != Mission::EnRoute) continue;
        m.phase = Mission::Lost;
        m.rest = 0;
        for (Vehicle& v : vehicles_)
            if (v.id == vehicle) {
                v.siren = false;
                v.scene = -1;
                if (v.after >= 0) { v.dest = v.after; v.after = -1; }
            }
        return true;
    }
    return false;
}

void World::update_errands() {
    if (adaptive) {
        if (stats_.ticks % 60 == 0) update_delays();
        net.refresh_routes(1);
    }
    for (Magnet& m : magnets_) {
        const double kerb = net.edges[m.edge].width / 2;
        for (std::size_t k = 0; k < m.berths.size(); ++k) {
            if (!m.berths[k]) continue;
            const Vehicle* v = find(m.berths[k]);
            const bool mine = v && v->magnet == m.id && v->berth == static_cast<int>(k);
            const bool still = v && v->edge == m.edge && v->s < m.berth_s(k) + 7 && v->d + v->half_width() > kerb - (m.bay > 0 ? -0.1 : 1.5);
            if (!mine && !still) m.berths[k] = 0;
        }
        for (Vehicle& v : vehicles_) {
            if (v.magnet != m.id || v.berth >= 0) continue;
            const double way = way_to(v, m.edge, 60);  // to where the street begins
            if (way > 1e8 || way + m.s0 > 70) continue;
            if (way > 0 && !net.edges[v.edge].connector && v.grant < 0) continue;  // may have to wait at the junction first
            // The furthest free place with room before it to pull in.
            int k = static_cast<int>(m.berths.size()) - 1;
            while (k >= 0 && (m.berths[k] || (k > 0 && m.berths[k - 1]))) --k;
            if (k >= 0 && way + m.berth_s(k) > 9 + v.v * v.v / (2.4 * comfort_brake(v))) { m.berths[k] = v.id; v.berth = k; v.dwell = 0; }
            else if (way + m.s0 < 8) { ++m.turned_away; v.magnet = 0; }  // full: drive on
        }
    }
    bool arrived = false;
    for (Mission& m : missions_) {
        if (m.phase != Mission::EnRoute) { m.rest -= kDt; continue; }
        if (!m.vehicle) continue;  // being set up
        const Vehicle* v = find(m.vehicle);
        m.elapsed += kDt;
        if (!v) {
            m.phase = m.leaves && m.distance < 40 ? Mission::Done : Mission::Lost;
            m.distance = 0;
        } else if (!m.leaves && (v->scene < 0 || v->dwell > 0)) {
            m.phase = Mission::OnScene;
            m.distance = 0;
        } else if (stats_.ticks % 6 == 0 || m.total == 0) {
            m.path = {v->edge};
            const Edge* e = &net.edges[v->edge];
            double left = -v->s;
            for (int link = v->link, hop = 0; hop < 600 && e->id != m.to && link >= 0 && link < static_cast<int>(e->links.size()); ++hop) {
                left += e->length();
                e = &net.edges[e->links[link].to];
                m.path.push_back(e->id);
                link = net.next_link(e->id, m.to);
            }
            m.distance = std::max(0.0, left + (m.leaves ? e->length() : m.s));
        }
        if (m.phase != Mission::EnRoute) { m.rest = 8; m.path.clear(); arrived = true; }
    }
    if (std::erase_if(missions_, [](const Mission& m) { return m.phase != Mission::EnRoute && m.rest <= 0; }) || arrived) set_targets();
}

// -------------------------------------------------------- regional traffic ----

bool World::set_region(const std::string& name) {
    //                       bike  car   van   bus   truck
    static const std::map<std::string, std::array<Mix, 2>> regions = {  // main roads, side streets
        {"motorbikes", {{{0.72, 0.18, 0.05, 0.03, 0.02}, {0.88, 0.09, 0.03}}}},
        {"urban",      {{{0.18, 0.58, 0.14, 0.05, 0.05}, {0.22, 0.65, 0.13}}}},
        {"commute",    {{{0.03, 0.88, 0.06, 0.02, 0.01}, {0.03, 0.91, 0.06}}}},
        {"freight",    {{{0.03, 0.32, 0.24, 0.06, 0.35}, {0.05, 0.60, 0.35}}}},
    };
    const auto it = regions.find(name);
    if (!name.empty() && it == regions.end()) return false;
    region_ = name;
    for (SpawnZone& z : zones_) {
        if (!z.entrance || z.home[static_cast<std::size_t>(VehicleClass::Emergency)] > 0.5) continue;
        z.mix = name.empty() ? z.home : it->second[net.edges[z.edge].rank < 2.6];
        z.pending_class = -1;
    }
    return true;
}

}  // namespace sim
