#include "sandbox/map_json.hpp"

#include <cmath>
#include <fstream>

namespace sandbox {

using nlohmann::json;

namespace {
constexpr std::size_t kMaxWays = 20000, kMaxPoints = 400000;
constexpr double kFar = 1e5;  // m; anything further out is not part of a 600 m circle

double number(const json& o, const char* key, double fallback, double lo, double hi) {
    const auto it = o.find(key);
    if (it == o.end() || it->is_null()) return fallback;
    if (!it->is_number()) throw sim::MapError(std::string("The map file is damaged: \"") + key + "\" should be a number.");
    const double v = it->get<double>();
    if (!std::isfinite(v) || v < lo || v > hi) throw sim::MapError(std::string("The map file is damaged: \"") + key + "\" is out of range.");
    return v;
}
bool flag(const json& o, const char* key) { const auto it = o.find(key); return it != o.end() && it->is_boolean() && it->get<bool>(); }
std::string text(const json& o, const char* key, std::size_t most = 120) {
    const auto it = o.find(key);
    return it != o.end() && it->is_string() ? it->get<std::string>().substr(0, most) : std::string();
}
}  // namespace

sim::MapSpec parse_map(const json& doc) {
    if (!doc.is_object() || text(doc, "format") != "traffic-sandbox-map") throw sim::MapError("This is not a sandbox map.");
    if (number(doc, "version", 1, 0, 1e6) > 1) throw sim::MapError("This map was saved by a newer version of the sandbox.");
    sim::MapSpec m;
    m.name = text(doc, "name");
    m.radius = number(doc, "radius", 350, 100, 1000);
    m.left_hand = text(doc, "drive") == "left";
    const auto ways = doc.find("ways");
    if (ways == doc.end() || !ways->is_array()) throw sim::MapError("This map has no roads.");
    if (ways->size() > kMaxWays) throw sim::MapError("This map is too large. Choose a smaller circle.");
    std::size_t points = 0;
    for (const json& w : *ways) {
        if (!w.is_object() || !w.contains("pts") || !w.contains("nodes")) continue;
        const json &pts = w["pts"], &nodes = w["nodes"];
        if (!pts.is_array() || !nodes.is_array() || pts.size() != 2 * nodes.size() || nodes.size() < 2) continue;
        if ((points += nodes.size()) > kMaxPoints) throw sim::MapError("This map is too large. Choose a smaller circle.");
        sim::MapWay way;
        way.kind = text(w, "kind");
        way.name = text(w, "name");
        way.link = flag(w, "link");
        way.oneway = flag(w, "oneway");
        way.roundabout = flag(w, "roundabout");
        way.lanes = static_cast<int>(number(w, "lanes", 0, 0, 30));
        way.fwd = static_cast<int>(number(w, "fwd", 0, 0, 30));
        way.bwd = static_cast<int>(number(w, "bwd", 0, 0, 30));
        way.speed = number(w, "speed", 0, 0, 300);
        way.width = number(w, "width", 0, 0, 200);
        way.level = static_cast<int>(number(w, "level", 0, -20, 20));
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            if (!nodes[i].is_number_integer() || !pts[2 * i].is_number() || !pts[2 * i + 1].is_number()) throw sim::MapError("The map file is damaged: a road has a bad point.");
            const sim::Vec2 p{pts[2 * i].get<double>(), pts[2 * i + 1].get<double>()};
            if (!(std::abs(p.x) < kFar && std::abs(p.y) < kFar)) throw sim::MapError("The map file is damaged: a road has a bad point.");
            way.nodes.push_back(nodes[i].get<int64_t>());
            way.pts.push_back(p);
        }
        m.ways.push_back(std::move(way));
    }
    if (const auto it = doc.find("controls"); it != doc.end() && it->is_array())
        for (const json& c : *it) {
            if (!c.is_object()) continue;
            const std::string kind = text(c, "kind");
            sim::MapControl k;
            if (kind == "signals") k.kind = sim::MapControl::Signals;
            else if (kind == "crossing") k.kind = sim::MapControl::Crossing;
            else if (kind == "bus_stop") k.kind = sim::MapControl::BusStop;
            else if (kind == "give_way") k.kind = sim::MapControl::GiveWay;
            else if (kind == "stop") k.kind = sim::MapControl::Stop;
            else continue;
            k.node = c.contains("node") && c["node"].is_number_integer() ? c["node"].get<int64_t>() : 0;
            k.p = {number(c, "x", 0, -kFar, kFar), number(c, "y", 0, -kFar, kFar)};
            k.signals = flag(c, "signals");
            m.controls.push_back(k);
        }
    return m;
}

json load_json(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw sim::MapError("Cannot open " + path);
    try { return json::parse(f); } catch (const json::exception&) { throw sim::MapError(path + " is not valid JSON."); }
}

}  // namespace sandbox
