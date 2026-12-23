#include "sandbox/place.hpp"

#include <cmath>
#include <filesystem>

#include "sandbox/map_json.hpp"

namespace sandbox {

using nlohmann::json;

namespace {

constexpr double kEarth = 6378137.0;

double r2(double v) { return std::round(v * 100) / 100; }
double num(const json& o, const char* key, double fallback = 0) {
    const auto it = o.find(key);
    if (it == o.end() || !it->is_number()) return fallback;
    const double v = it->get<double>();
    return std::isfinite(v) ? v : fallback;
}
std::string str(const json& o, const char* key, const std::string& fallback = "") {
    const auto it = o.find(key);
    return it != o.end() && it->is_string() ? it->get<std::string>().substr(0, 60) : fallback;
}
const json& list(const json& o, const char* key) {
    static const json none = json::array();
    const auto it = o.find(key);
    return it != o.end() && it->is_array() ? *it : none;
}

// Edits refer to places on the map, never to ids: x, y and direction as they
// appear on a map with north up.
json spot(const sim::Edge& e, double s, double side) {
    const sim::Pose p = e.spine.eval(s, 0);
    return {r2(p.p.x), r2(side * p.p.y), r2(side * p.yaw)};
}
struct Found { int edge = -1; double s = 0, d = 0; };
Found find_spot(const sim::Network& n, const json& at, double side, bool in_use) {
    Found best;
    if (!at.is_array() || at.size() != 3 || !at[0].is_number() || !at[1].is_number() || !at[2].is_number()) return best;
    const sim::Vec2 p{at[0].get<double>(), side * at[1].get<double>()};
    const double yaw = side * at[2].get<double>();
    double near = 2.5;
    for (const sim::Edge& e : n.edges) {
        if (e.connector || (in_use ? e.flow != sim::Flow::Open : e.reversed)) continue;
        const sim::Vec2 q = e.spine.project(p);
        const sim::Pose c = e.spine.eval(q.x, 0);
        const double off = (c.p - p).norm();
        if (off < near && std::abs(sim::wrap_angle(c.yaw - yaw)) < 0.6) { near = off; best = {e.id, q.x, q.y}; }
    }
    return best;
}

const char* const kFlows[] = {"both", "along", "against", "closed"};

json edits_of(const sim::World& w, double side) {
    const sim::Network& n = w.net;
    json roads = json::array(), junctions = json::array(), zones = json::array(), obstacles = json::array(), magnets = json::array();
    for (const sim::Edge& e : n.edges) {
        if (e.connector || w.street_of(e.id) != e.id) continue;
        const sim::RoadState r = w.road_state(e.id);
        if (r == sim::RoadState{}) continue;
        roads.push_back({{"at", spot(e, e.length() / 2, side)}, {"flow", kFlows[r.flow]}, {"kerb", r.kerb}, {"centre", r.centre}, {"speed", r2(r.speed * 3.6)}});
    }
    for (const sim::Junction& j : n.junctions) {
        const sim::JunctionState q = w.junction_state(j.id);
        if (q == w.built_junction(j.id)) continue;
        json yields = json::array(), bans = json::array();
        for (int a : q.yields) yields.push_back(spot(n.edges[a], n.edges[a].length(), side));
        for (int c : q.bans) bans.push_back({spot(n.edges[n.edges[c].from], n.edges[n.edges[c].from].length(), side), spot(n.edges[n.edges[c].to], 0, side)});
        junctions.push_back({{"at", {r2(j.center.x), r2(side * j.center.y)}}, {"lights", q.lights}, {"yellow", q.yellow}, {"greens", q.greens}, {"yields", yields}, {"bans", bans}});
    }
    for (const sim::SpawnZone& z : w.zones())
        if (!z.entrance)
            zones.push_back({{"at", spot(n.edges[z.edge], (z.s0 + z.s1) / 2, side)}, {"length", r2(z.s1 - z.s0)}, {"d", {r2(z.d0), r2(z.d1)}}, {"rate", z.rate}, {"mix", z.mix}, {"active", z.active}});
    for (const sim::Obstacle& o : w.obstacles())
        if (o.user) obstacles.push_back({{"kind", o.kind == sim::ObstacleKind::Cone ? "cone" : "barrier"}, {"x", r2(o.obb.c.x)}, {"y", r2(side * o.obb.c.y)}, {"yaw", r2(side * o.yaw)}});
    for (const sim::Magnet& m : w.magnets())
        magnets.push_back({{"at", spot(n.edges[m.edge], (m.s0 + m.s1) / 2, side)}, {"length", r2(m.s1 - m.s0)}, {"kind", m.kind}, {"label", m.label}, {"pull", m.pull}, {"pause", m.pause}});
    return {{"roads", roads}, {"junctions", junctions}, {"zones", zones}, {"obstacles", obstacles}, {"magnets", magnets},
            {"demand", w.settings.demand}, {"region", w.region()}};
}

int apply_edits(sim::World& w, const json& edits, double side) {
    if (!edits.is_object()) return 0;
    int skipped = 0;
    const auto count = [&](bool ok) { if (!ok) ++skipped; };
    sim::Network& n = w.net;
    for (const json& r : list(edits, "roads")) {
        const Found f = find_spot(n, r.value("at", json()), side, false);
        if (f.edge < 0) { ++skipped; continue; }
        const int street = w.street_of(f.edge);
        sim::RoadState s;
        const std::string flow = str(r, "flow", "both");
        for (int k = 0; k < 4; ++k) if (flow == kFlows[k]) s.flow = k;
        for (int k = 0; k < 2; ++k)
            for (auto [key, to] : {std::pair{"kerb", &s.kerb}, std::pair{"centre", &s.centre}})
                if (const json& v = list(r, key); v.size() == 2 && v[k].is_number_integer()) (*to)[k] = std::clamp(v[k].get<int>(), 0, 8);
        if (const double v = num(r, "speed"); v > 0) s.speed = std::clamp(v, 20.0, 90.0) / 3.6;
        count(w.edit_road(street, s).empty());
    }
    for (int t = 0; t < 5; ++t) w.tick();  // nobody is on the roads yet, so changes of direction complete at once
    for (const json& q : list(edits, "junctions")) {
        const json& at = list(q, "at");
        int best = -1;
        double near = 6;
        if (at.size() == 2 && at[0].is_number() && at[1].is_number())
            for (const sim::Junction& j : n.junctions)
                if (const double d = (j.center - sim::Vec2{at[0].get<double>(), side * at[1].get<double>()}).norm(); d < near) { near = d; best = j.id; }
        if (best < 0) { ++skipped; continue; }
        sim::JunctionState s = w.junction_state(best);
        s.lights = q.contains("lights") && q["lights"].is_boolean() ? q["lights"].get<bool>() : s.lights;
        s.yellow = std::clamp(num(q, "yellow", s.yellow), 2.0, 8.0);
        s.greens.clear();
        for (const json& g : list(q, "greens")) if (g.is_number()) s.greens.push_back(std::clamp(g.get<double>(), 4.0, 120.0));
        s.yields.clear();
        s.bans.clear();
        const sim::Junction& j = n.junctions[best];
        // Which of these ribbons has its end (or start) nearest to a saved spot?
        const auto nearest = [&](const std::vector<int>& of, const json& p, bool end) {
            int hit = -1;
            double close = 2.5;
            if (!p.is_array() || p.size() != 3 || !p[0].is_number() || !p[1].is_number() || !p[2].is_number()) return hit;
            for (int e : of) {
                const sim::Pose c = n.edges[e].spine.eval(end ? n.edges[e].length() : 0, 0);
                const double d = (c.p - sim::Vec2{p[0].get<double>(), side * p[1].get<double>()}).norm() + std::abs(sim::wrap_angle(c.yaw - side * p[2].get<double>()));
                if (d < close) { close = d; hit = e; }
            }
            return hit;
        };
        for (const json& y : list(q, "yields")) if (const int a = nearest(j.approaches, y, true); a >= 0) s.yields.push_back(a);
        for (const json& b : list(q, "bans")) {
            if (!b.is_array() || b.size() != 2) continue;
            const int from = nearest(j.approaches, b[0], true), to = nearest(j.exits, b[1], false);
            for (int c : j.connectors) if (n.edges[c].from == from && n.edges[c].to == to) s.bans.push_back(c);
        }
        count(w.edit_junction(best, s).empty());
    }
    for (const json& z : list(edits, "zones")) {
        const Found f = find_spot(n, z.value("at", json()), side, true);
        const double half = num(z, "length") / 2;
        const json& d = list(z, "d");
        if (f.edge < 0 || d.size() != 2 || !d[0].is_number() || !d[1].is_number()) { ++skipped; continue; }
        sim::Mix mix{};
        for (std::size_t c = 0; c < mix.size() && c < list(z, "mix").size(); ++c) if (z["mix"][c].is_number()) mix[c] = std::clamp(z["mix"][c].get<double>(), 0.0, 1000.0);
        const uint32_t id = w.add_zone(f.edge, f.s - half, f.s + half, d[0].get<double>(), d[1].get<double>(), num(z, "rate", 30), mix, true);
        if (id && z.contains("active") && z["active"].is_boolean()) w.zone(id)->active = z["active"].get<bool>();
        count(id);
    }
    for (const json& o : list(edits, "obstacles"))
        count(w.add_obstacle(str(o, "kind") == "barrier" ? sim::ObstacleKind::Barrier : sim::ObstacleKind::Cone, {num(o, "x", 1e9), side * num(o, "y", 1e9)}, side * num(o, "yaw"), true));
    for (const json& m : list(edits, "magnets")) {
        const Found f = find_spot(n, m.value("at", json()), side, true);
        const double half = num(m, "length") / 2;
        count(f.edge >= 0 && w.add_magnet(f.edge, f.s - half, f.s + half, str(m, "kind", "mall"), str(m, "label"), num(m, "pull", 0.4), num(m, "pause", 5), true));
    }
    w.settings.demand = std::clamp(num(edits, "demand", w.settings.demand), 0.0, 4.0);
    w.set_region(str(edits, "region"));
    return skipped;
}

// The cleaned network, for anybody who wants to use the file elsewhere.
json streets_of(const sim::World& w, double side) {
    json out = json::array();
    for (const sim::Edge& e : w.net.edges) {
        if (e.connector || e.flow != sim::Flow::Open) continue;
        json pts = json::array();
        const int n = std::max(1, static_cast<int>(std::ceil(e.length() / 10)));
        for (int i = 0; i <= n; ++i) {
            const sim::Pose p = e.spine.eval(e.length() * i / n, 0);
            pts.push_back({r2(p.p.x), r2(side * p.p.y), r2(p.z)});
        }
        out.push_back({{"name", e.name}, {"lanes", e.lanes}, {"width", r2(e.width)}, {"speed", std::round(e.speed_limit * 3.6)}, {"centreline", pts}});
    }
    return out;
}

}  // namespace

std::vector<Preset> list_presets(const std::string& data) {
    const Preset known[] = {
        {"osm_hcmc", "hcmc", "", "A three-lane roundabout round a small lake. Most of the traffic is motorbikes."},
        {"osm_shibuya", "shibuya", "", "A dense grid of signalled junctions under an urban motorway. Traffic keeps left."},
        {"osm_berlin", "berlin", "", "A wide multi-lane roundabout with lights, fed by five main roads."},
    };
    std::vector<Preset> out;
    for (Preset p : known) {
        p.file = data + "/osm/" + p.file + ".json";
        if (!std::filesystem::exists(p.file)) continue;
        try {
            const json d = load_json(p.file);
            p.name = str(d, "name", p.id);
            p.lat = num(d, "lat"); p.lon = num(d, "lon"); p.radius = num(d, "radius");
            out.push_back(p);
        } catch (const std::exception&) {}  // a damaged file is simply not offered
    }
    return out;
}

Place open_place(const json& doc, const std::string& id) {
    Place p;
    if (doc.is_object() && str(doc, "format") == "traffic-sandbox-map" && doc.contains("base")) {  // a changed built-in scenario
        p.scene = sim::make_scenario(str(doc, "base"));
    } else {
        const sim::MapSpec spec = parse_map(doc);
        sim::ImportReport report;
        p.scene = sim::import_map(spec, 1, &report);
        p.notes = std::move(report.notes);
        p.side = spec.left_hand ? -1 : 1;
        p.spec = doc;
        p.spec.erase("edits");
        p.spec.erase("streets");
        char at[80];
        std::snprintf(at, sizeof at, "map:%.5f,%.5f,%.0f", num(doc, "lat"), num(doc, "lon"), spec.radius);
        p.scene.info.id = id.empty() ? at : id;
        for (sim::CameraView* v : {&p.scene.info.overview, &p.scene.info.street, &p.scene.info.hero}) { v->y *= p.side; v->ty *= p.side; }
        if (id == "osm_hcmc") p.scene.world->set_region("motorbikes");
    }
    if (const auto e = doc.find("edits"); e != doc.end()) p.skipped = apply_edits(*p.scene.world, *e, p.side);
    p.scene.world->forget_edits();
    return p;
}

json save_place(const Place& p) {
    json out;
    if (p.spec.is_null()) {
        out = {{"format", "traffic-sandbox-map"}, {"version", 1}, {"base", p.scene.info.id}, {"name", p.scene.info.name}};
    } else {
        out = p.spec;
        const double lat = num(out, "lat"), lon = num(out, "lon"), r = num(out, "radius", 350), deg = 180 / sim::kPi;
        const double dy = r / kEarth * deg, dx = dy / std::cos(lat / deg);
        out["bounds"] = {{"south", lat - dy}, {"west", lon - dx}, {"north", lat + dy}, {"east", lon + dx}};
        out["streets"] = streets_of(*p.scene.world, p.side);
    }
    out["edits"] = edits_of(*p.scene.world, p.side);
    return out;
}

}  // namespace sandbox
