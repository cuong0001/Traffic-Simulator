#include "sandbox/encode.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace sandbox {

namespace {

// Short decimals: a centimetre is plenty for drawing and keeps the JSON small.
double r2(double v) { return std::round(v * 100) / 100; }
double r4(double v) { return std::round(v * 10000) / 10000; }

template <class T>
void put(std::string& out, T v) {  // every platform this runs on is little-endian
    char b[sizeof(T)];
    std::memcpy(b, &v, sizeof(T));
    out.append(b, sizeof(T));
}

const char* turn_name(sim::Turn t, double side) {
    static const char* names[] = {"straight", "left", "right", "merge", "exit"};
    if (side < 0 && (t == sim::Turn::Left || t == sim::Turn::Right)) return t == sim::Turn::Left ? "right" : "left";
    return names[static_cast<int>(t)];
}

json view(const sim::CameraView& c) { return {c.x, c.y, c.z, c.tx, c.ty, c.tz}; }

json ribbon(const sim::Edge& e, double side) {
    const double step = e.connector ? 1.0 : 2.0;
    const int n = std::max(1, static_cast<int>(std::ceil(e.length() / step)));
    json pts = json::array();
    for (int i = 0; i <= n; ++i) {
        const sim::Pose p = e.spine.eval(e.length() * i / n, 0);
        for (double v : {r4(p.p.x), r4(side * p.p.y), r4(p.z), r4(side * p.yaw)}) pts.push_back(v);
    }
    return pts;
}

json limits_of(const sim::Edge& e) {
    json limits = json::array();
    for (const auto& l : e.limits) limits.push_back({l.s, l.lo, l.hi});
    return limits;
}

json edge(const sim::Edge& e, double side) {
    json links = json::array();
    for (const auto& l : e.links) links.push_back({{"to", l.to}, {"turn", turn_name(l.turn, side)}});
    json out = {{"id", e.id}, {"connector", e.connector}, {"len", r4(e.length())}, {"width", e.width}, {"lanes", e.lanes},
                {"speed", e.speed_limit}, {"pts", ribbon(e, side)}, {"links", links}, {"limits", limits_of(e)},
                {"end", e.end_junction}, {"start", e.start_junction}, {"stop", e.stop_line}, {"stopBike", e.stop_line_bike},
                {"box", e.waiting_box}, {"junction", e.junction}, {"from", e.from}, {"to", e.to},
                {"turn", turn_name(e.turn, side)}, {"group", e.signal_group}};
    if (!e.connector) {
        out["name"] = e.name;
        out["rank"] = r2(e.rank);
        out["twin"] = e.twin;
        out["ring"] = e.ring;
        out["crossing"] = e.crossing;
        if (e.reversed) out["reverses"] = e.rev;
    }
    return out;
}

json signal(const sim::Signal& s) {
    json phases = json::array();
    for (const auto& p : s.phases) phases.push_back(p.groups);
    return {{"id", s.id}, {"junction", s.junction}, {"groups", s.groups}, {"phases", phases}, {"on", s.on}};
}

json junction(const sim::Junction& j, double side) {
    return {{"id", j.id}, {"x", j.center.x}, {"y", side * j.center.y}, {"r", j.radius}, {"signal", j.signal},
            {"roundabout", j.roundabout}, {"approaches", j.approaches}, {"exits", j.exits}};
}

}  // namespace

json encode_hello(const std::vector<Preset>& presets_on_disk) {
    json scenarios = json::array(), classes = json::array(), presets = json::object();
    for (const auto& s : sim::scenario_list()) scenarios.push_back({{"id", s.id}, {"name", s.name}, {"blurb", s.blurb}});
    for (int c = 0; c < sim::kClassCount; ++c) {
        const auto& s = sim::spec_of(static_cast<sim::VehicleClass>(c));
        classes.push_back({{"name", s.name}, {"length", s.length}, {"width", s.width}, {"height", s.height}, {"wheelbase", s.wheelbase}});
    }
    for (const char* p : {"balanced", "rush", "motorbikes", "freight", "emergency"}) presets[p] = sim::mix_preset(p);
    json places = json::array();
    for (const Preset& p : presets_on_disk) places.push_back({{"id", p.id}, {"name", p.name}, {"blurb", p.blurb}, {"lat", p.lat}, {"lon", p.lon}, {"radius", p.radius}});
    return {{"t", "hello"}, {"scenarios", scenarios}, {"places", places}, {"classes", classes}, {"presets", presets}};
}

json encode_world(const Place& place, uint32_t epoch) {
    const sim::Scenario& sc = place.scene;
    const double side = place.side;
    const sim::Network& n = sc.world->net;
    json edges = json::array(), junctions = json::array(), signals = json::array(), walks = json::array(),
         stops = json::array(), props = json::array();
    for (const sim::Edge& e : n.edges) edges.push_back(edge(e, side));
    for (const auto& j : n.junctions) junctions.push_back(junction(j, side));
    for (const auto& s : n.signals) signals.push_back(signal(s));
    for (const auto& c : n.crosswalks)
        walks.push_back({{"id", c.id}, {"a", {c.a.x, side * c.a.y}}, {"b", {c.b.x, side * c.b.y}}, {"width", c.width}});
    for (const auto& b : n.bus_stops)
        stops.push_back({{"id", b.id}, {"edge", b.edge}, {"s", b.s}, {"bay0", b.bay0}, {"bay1", b.bay1}, {"bayWidth", b.bay_width}});
    for (const auto& p : sc.props)
        props.push_back({{"kind", p.kind}, {"x", p.x}, {"y", p.y}, {"z", p.z}, {"yaw", p.yaw}, {"size", p.size}});
    const auto& b = n.bounds();
    json out = {{"t", "world"}, {"epoch", epoch}, {"id", sc.info.id}, {"name", sc.info.name}, {"blurb", sc.info.blurb},
            {"edges", edges}, {"junctions", junctions}, {"signals", signals}, {"crosswalks", walks}, {"busStops", stops},
            {"props", props}, {"bounds", {b.x0, std::min(side * b.y0, side * b.y1), b.x1, std::max(side * b.y0, side * b.y1)}}, {"mirror", side < 0},
            {"views", {{"overview", view(sc.info.overview)}, {"street", view(sc.info.street)}, {"hero", view(sc.info.hero)}}}};
    if (!place.spec.is_null()) {
        json real = json::object();
        for (const char* key : {"lat", "lon", "radius", "drive", "credit", "taken", "buildings", "areas", "controls"})
            if (const auto it = place.spec.find(key); it != place.spec.end()) real[key] = *it;
        out["place"] = std::move(real);
    }
    return out;
}

json encode_roads(const sim::World& w, double side, std::size_t known) {
    const sim::Network& n = w.net;
    json edges = json::array(), state = json::array(), limits = json::object(), bans = json::array(), streets = json::array(), junctions = json::array(), signals = json::array();
    for (std::size_t k = known; k < n.edges.size(); ++k) edges.push_back(edge(n.edges[k], side));
    for (const sim::Edge& e : n.edges) {
        if (e.connector) { if (e.banned) bans.push_back(e.id); continue; }
        state.push_back({e.id, static_cast<int>(e.flow), std::round(e.speed_limit * 3.6), e.yields ? 1 : 0, r2(e.stop_line)});
        if (!e.limits.empty()) limits[std::to_string(e.id)] = limits_of(e);
        if (w.street_of(e.id) != e.id) continue;
        const sim::RoadState r = w.road_state(e.id);
        if (r == sim::RoadState{}) continue;
        streets.push_back({{"id", e.id}, {"flow", r.flow}, {"kerb", r.kerb}, {"centre", r.centre}, {"speed", std::round(r.speed * 3.6)}});
    }
    for (const auto& j : n.junctions) junctions.push_back(junction(j, side));
    for (const auto& s : n.signals) signals.push_back(signal(s));
    json groups = json::array();
    for (const sim::Edge& e : n.edges) if (e.connector && e.signal_group >= 0) { groups.push_back(e.id); groups.push_back(e.signal_group); }
    return {{"t", "roads"}, {"edges", edges}, {"state", state}, {"limits", limits}, {"bans", bans}, {"streets", streets},
            {"junctions", junctions}, {"signals", signals}, {"groups", groups}};
}

json encode_items(const sim::World& w, double side) {
    json obstacles = json::array(), zones = json::array(), magnets = json::array();
    for (const auto& o : w.obstacles())
        obstacles.push_back({{"id", o.id}, {"kind", o.kind == sim::ObstacleKind::Cone ? "cone" : "barrier"},
                             {"x", r4(o.obb.c.x)}, {"y", r4(side * o.obb.c.y)}, {"z", r4(o.obb.z)}, {"yaw", r4(side * o.yaw)}, {"user", o.user},
                             {"work", o.work}});
    for (const auto& m : w.magnets())
        magnets.push_back({{"id", m.id}, {"edge", m.edge}, {"s0", r2(m.s0)}, {"s1", r2(m.s1)}, {"kind", m.kind}, {"label", m.label},
                           {"pull", m.pull}, {"pause", m.pause}, {"bay", m.bay}, {"places", m.berths.size()}});
    for (const auto& z : w.zones())
        if (!z.entrance)
            zones.push_back({{"id", z.id}, {"edge", z.edge}, {"s0", r2(z.s0)}, {"s1", r2(z.s1)}, {"d0", r2(z.d0)}, {"d1", r2(z.d1)},
                             {"rate", z.rate}, {"mix", z.mix}, {"active", z.active}});
    return {{"t", "items"}, {"obstacles", obstacles}, {"zones", zones}, {"magnets", magnets}, {"undo", w.undo_depth()}, {"redo", w.redo_depth()}};
}

json encode_signals(const sim::World& w) {
    json out = json::array();
    for (const auto& s : w.net.signals) {
        std::string lights;
        json left = json::array();
        for (int g = 0; g < s.groups; ++g) {
            lights += "RYG"[static_cast<int>(s.light(g))];
            left.push_back(std::ceil(s.remaining(g)));
        }
        json greens = json::array();
        for (const auto& p : s.phases) greens.push_back(p.green * s.time_scale);
        out.push_back({{"phase", s.phase}, {"locked", s.locked}, {"lights", lights}, {"left", left}, {"siren", s.preempt_group >= 0},
                       {"greens", greens}, {"yellow", s.yellow}});
    }
    return out;
}

json encode_crosswalks(const sim::World& w) {
    json out = json::array();
    for (const auto& c : w.net.crosswalks)
        out.push_back({{"state", c.walking() ? "walk" : c.warning() ? "warn" : "wait"},
                       {"k", r4(c.walking() ? (c.t - (c.period - c.walk)) / c.walk : 0)}});
    return out;
}

json encode_stats(const sim::World& w) {
    const auto& s = w.stats();
    json stuck = json::array();
    for (const auto& v : w.vehicles()) if (v.state == sim::State::Stuck) stuck.push_back(v.id);
    return {{"vehicles", w.vehicles().size()}, {"spawned", s.spawned}, {"completed", s.completed}, {"overlaps", s.overlaps},
            {"worst", r4(s.worst_overlap)}, {"interventions", s.interventions}, {"assists", s.assists}, {"crashes", s.crashes},
            {"mean", r2(s.mean_speed)}, {"flow", r2(s.throughput)}, {"stuck", stuck}};
}

json encode_errands(const sim::World& w) {
    const sim::Kpi& k = w.kpi();
    json magnets = json::array(), missions = json::array();
    for (const auto& m : w.magnets()) {
        int coming = 0;
        for (const auto& v : w.vehicles()) coming += v.magnet == m.id;
        magnets.push_back({{"id", m.id}, {"arrivals", m.arrivals}, {"full", m.turned_away}, {"coming", coming},
                           {"taken", std::count_if(m.berths.begin(), m.berths.end(), [](uint32_t b) { return b != 0; })}});
    }
    static const char* phases[] = {"driving", "arrived", "done", "lost"};
    for (const auto& m : w.missions())
        missions.push_back({{"id", m.vehicle}, {"cls", static_cast<int>(m.cls)}, {"phase", phases[m.phase]}, {"elapsed", r2(m.elapsed)},
                            {"distance", std::round(m.distance)}, {"total", std::round(m.total)}, {"to", m.to}, {"s", r2(m.s)}, {"leaves", m.leaves}, {"path", m.path}});
    return {{"kpi", {{"speed", r2(k.speed)}, {"flow", r2(k.throughput)}, {"delay", r2(k.delay)}, {"congested", r4(k.congested)}, {"span", k.span}}},
            {"magnets", magnets}, {"missions", missions}};
}

json encode_vehicle(const sim::World& w, const sim::Vehicle& v, double side) {
    const sim::Edge& e = w.net.edges[v.edge];
    json threat = nullptr;
    if (v.threat.kind != sim::ThreatKind::None && v.threat.gap < 1e8) {
        static const char* kinds[] = {"none", "vehicle", "obstacle", "signal", "right of way", "crosswalk", "bus stop", "road edge", "merge"};
        threat = {{"kind", kinds[static_cast<int>(v.threat.kind)]}, {"gap", r2(v.threat.gap)}, {"id", v.threat.id},
                  {"ttc", v.threat.ttc < 1e3 ? json(r2(v.threat.ttc)) : json(nullptr)},
                  {"speed", r2(v.threat.speed)}, {"x", r2(v.threat.point.x)}, {"y", r2(side * v.threat.point.y)}};
    }
    return {{"t", "vehicle"}, {"id", v.id}, {"cls", static_cast<int>(v.cls)}, {"state", static_cast<int>(v.state)},
            {"kmh", r2(v.v * 3.6)}, {"accel", r2(v.a)}, {"steer", r2(side * v.steer * 180 / sim::kPi)}, {"lateral", r2(side * v.v_lat)},
            {"edge", v.edge}, {"s", r2(v.s)}, {"d", r2(v.d)}, {"limit", r2(e.speed_limit * 3.6)}, {"inJunction", e.connector}, {"street", e.name},
            {"visiting", v.magnet},
            {"wait", r2(v.stuck_time)}, {"boost", r2(v.boost)}, {"stalled", v.stalled}, {"crashed", v.crashed},
            {"siren", v.siren}, {"length", v.spec->length}, {"width", v.spec->width}, {"threat", threat}};
}

json encode_debug(const sim::World& w, uint32_t only, double side) {
    json list = json::array(), cells = json::array();
    for (const auto& v : w.vehicles()) {
        if (only && v.id != only) continue;
        const auto pts = w.corridor_of(v.id);
        json path = json::array();
        // The corridor only matters as far as the vehicle can see trouble; every other point draws the same line.
        for (std::size_t k = 0; k < pts.size(); k += 2) for (double c : {pts[k].p.x, side * pts[k].p.y, pts[k].z}) path.push_back(r2(c));
        json one = {{"id", v.id}, {"path", path}};
        if (v.threat.kind != sim::ThreatKind::None && v.threat.gap < 1e8)
            one["threat"] = {static_cast<int>(v.threat.kind), r2(v.threat.point.x), r2(side * v.threat.point.y), r2(v.threat.gap)};
        list.push_back(std::move(one));
    }
    for (const sim::Vec2 c : w.occupied_cells()) { cells.push_back(r2(c.x)); cells.push_back(r2(side > 0 ? c.y : -c.y - sim::SpatialHash::kCell)); }
    return {{"t", "debug"}, {"list", list}, {"cells", cells}, {"cell", sim::SpatialHash::kCell}};
}

std::string encode_snapshot(const sim::World& w, uint32_t epoch, double physics_ms, double side) {
    const auto& s = w.stats();
    std::string out;
    const std::size_t n = std::min<std::size_t>(w.vehicles().size(), 65535);
    out.reserve(40 + n * 56);
    put(out, uint32_t{0x33445254});
    put(out, uint16_t{1});
    put(out, static_cast<uint16_t>(n));
    put(out, w.time());
    put(out, epoch);
    put(out, static_cast<uint32_t>(s.overlaps));
    put(out, static_cast<float>(s.mean_speed));
    put(out, static_cast<float>(s.throughput));
    put(out, static_cast<float>(physics_ms));
    put(out, static_cast<uint32_t>(s.interventions));
    for (std::size_t i = 0; i < n; ++i) {
        const sim::Vehicle& v = w.vehicles()[i];
        // A light touch on the pedal is not a brake light; standing still with a foot on it is.
        const bool brake = !v.immobile() && (v.a < -0.5 || (v.v < 0.2 && v.accel_cmd <= 0.05));
        uint16_t flags = 0;
        if (brake) flags |= 1;
        if (v.blinker * side < 0) flags |= 2;
        if (v.blinker * side > 0) flags |= 4;
        if (v.immobile()) flags |= 8;
        if (v.siren) flags |= 16;
        if (v.stalled) flags |= 32;
        if (v.crashed) flags |= 64;
        if (v.state == sim::State::Stuck) flags |= 128;
        if (v.alert) flags |= 256;
        put(out, v.id);
        put(out, static_cast<uint8_t>(v.cls));
        put(out, static_cast<uint8_t>(v.state));
        put(out, flags);
        const double gap = v.threat.kind == sim::ThreatKind::None ? 99 : std::min(99.0, v.threat.gap / std::max(0.5, v.v));
        for (double f : {v.pose.p.x, side * v.pose.p.y, v.pose.z, side * v.pose.yaw, v.pose.pitch + v.body_pitch, side * v.body_roll, v.v, v.a, side * v.steer, side * v.v_lat,
                         static_cast<double>(v.paint), gap})
            put(out, static_cast<float>(f));
    }
    return out;
}

}  // namespace sandbox
