#include "sandbox/session.hpp"

#include "sandbox/map_json.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <thread>

#ifdef _WIN32
  #define WIN32_LEAN_AND_MEAN
  #ifndef NOMINMAX
    #define NOMINMAX
  #endif
  #include <windows.h>
#endif

namespace sandbox {

namespace {

constexpr double kSnapshotEvery = 1.0 / 30, kStatusEvery = 0.1, kVehicleEvery = 0.1, kDebugEvery = 1.0 / 15;
constexpr double kStepBudget = 0.026;  // s of stepping before the next snapshot must go out
constexpr double kWarmUp = 40.0;       // s simulated before a scenario is shown, so streets are not empty
constexpr double kWarmUpTime = 1.5;    // s of real time that may take

double seconds() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

// The waits of the standard library are only good to 16 ms with MinGW.
void rest_for(double s) {
    if (s <= 0) return;
#ifdef _WIN32
    Sleep(static_cast<DWORD>(s * 1000));
#else
    std::this_thread::sleep_for(std::chrono::duration<double>(s));
#endif
}

[[noreturn]] void refuse(const std::string& why) { throw std::invalid_argument(why); }

double number(const json& m, const char* key) {
    const auto it = m.find(key);
    if (it == m.end() || !it->is_number()) refuse(std::string("'") + key + "' must be a number");
    const double v = it->get<double>();
    if (!std::isfinite(v)) refuse(std::string("'") + key + "' must be finite");
    return v;
}
double number(const json& m, const char* key, double fallback) { return m.contains(key) ? number(m, key) : fallback; }
double number_in(const json& m, const char* key, double lo, double hi) {
    const double v = number(m, key);
    if (v < lo || v > hi) refuse(std::string("'") + key + "' is out of range");
    return v;
}
uint32_t id_of(const json& m, const char* key = "id") { return static_cast<uint32_t>(number_in(m, key, 0, 4294967295.0)); }
// At most `most` letters, never half of one.
std::string letters(const std::string& s, std::size_t most) {
    std::size_t k = 0;
    for (; k < s.size(); ++k) if ((s[k] & 0xC0) != 0x80 && most-- == 0) break;
    return s.substr(0, k);
}
int index_of(const json& m, const char* key, std::size_t count) {
    const double v = number(m, key);
    if (v < 0 || v >= static_cast<double>(count)) refuse(std::string("no such ") + key);
    return static_cast<int>(v);
}
bool flag(const json& m, const char* key) {
    const auto it = m.find(key);
    if (it == m.end() || !it->is_boolean()) refuse(std::string("'") + key + "' must be true or false");
    return it->get<bool>();
}
std::string text(const json& m, const char* key) {
    const auto it = m.find(key);
    if (it == m.end() || !it->is_string()) refuse(std::string("'") + key + "' must be text");
    return it->get<std::string>();
}

sim::Mix mix_of(const json& v) {
    if (v.is_string()) return sim::mix_preset(v.get<std::string>());
    if (!v.is_array() || v.size() + 1 < sim::kClassCount || v.size() > sim::kClassCount)  // the police may be left out
        refuse("a mix is a preset name or one weight per class");
    sim::Mix mix{};
    double sum = 0;
    for (std::size_t c = 0; c < v.size(); ++c) {
        if (!v[c].is_number()) refuse("mix weights must be numbers");
        mix[c] = std::clamp(v[c].get<double>(), 0.0, 1000.0);
        sum += mix[c];
    }
    if (sum <= 0) refuse("at least one class needs a weight");
    return mix;
}

// What the intensity slider means, from an empty town to more than it can take.
double demand_at(double percent) {
    static const std::pair<double, double> curve[] = {{0, 0}, {25, 0.5}, {50, 1.0}, {80, 1.8}, {100, 2.6}};
    for (std::size_t k = 1; k < std::size(curve); ++k)
        if (percent <= curve[k].first)
            return sim::lerp(curve[k - 1].second, curve[k].second, (percent - curve[k - 1].first) / (curve[k].first - curve[k - 1].first));
    return curve[4].second;
}

}  // namespace

Session::Session(const std::string& scenario, const std::string& data) : presets_(list_presets(data)) { load(scenario); }

void Session::load(const std::string& id) {
    const auto real = std::find_if(presets_.begin(), presets_.end(), [&](const Preset& p) { return p.id == id; });
    if (real != presets_.end()) {
        json doc = load_json(real->file);
        Place p = open_place(doc, id);
        opened_ = std::move(doc);
        show(std::move(p));
    } else {
        Place p;
        p.scene = sim::make_scenario(id);
        opened_ = nullptr;
        show(std::move(p));
    }
}

void Session::show(Place p) {
    // Weather, temperament and how busy it is are the player's choice and survive a change of scene.
    if (place_.scene.world) {
        const sim::Settings keep = world().settings;
        const double demand = p.skipped || p.scene.world->settings.demand != 1.0 ? p.scene.world->settings.demand : keep.demand;
        p.scene.world->settings = keep;
        p.scene.world->settings.demand = demand;
        if (demand != keep.demand) intensity_ = -1;
    }
    place_ = std::move(p);
    ++epoch_;
    const double until = seconds() + kWarmUpTime;
    for (int k = 0; k < static_cast<int>(kWarmUp / sim::kDt) && seconds() < until; ++k) world().tick();
    owed_ = 0;
    seen_overlaps_ = world().stats().overlaps;
    seen_crashes_ = world().stats().crashes;
    for (Client& c : clients_) c.selected = 0;
    known_edges_ = world().net.edges.size();
    sent_roads_ = world().road_version();
    broadcast(encode_world(place_, epoch_));
    broadcast(encode_roads(world(), place_.side, known_edges_));
    items_dirty_ = dirty_ = true;
}

// ------------------------------------------------------------ connections ----

WebSocketEvents Session::events() {
    return {[this](const std::shared_ptr<WebSocket>& ws) { post({Mail::Opened, ws, {}}); },
            [this](const std::shared_ptr<WebSocket>& ws) { post({Mail::Closed, ws, {}}); },
            [this](const std::shared_ptr<WebSocket>& ws, std::string t) { post({Mail::Text, ws, std::move(t)}); }};
}

void Session::post(Mail m) {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        inbox_.push_back(std::move(m));
    }
    wake_.notify_one();
}

void Session::stop() {
    stop_ = true;
    wake_.notify_one();
}

void Session::drain_inbox() {
    std::vector<Mail> mail;
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        mail.swap(inbox_);
    }
    for (Mail& m : mail) {
        const auto at = std::find_if(clients_.begin(), clients_.end(), [&](const Client& c) { return c.socket == m.from; });
        if (m.kind == Mail::Opened) {
            clients_.push_back({m.from});
            m.from->send_text(encode_hello(presets_).dump());
            m.from->send_text(encode_world(place_, epoch_).dump());
            m.from->send_text(encode_roads(world(), place_.side, world().net.edges.size()).dump());
            m.from->send_text(encode_items(world(), place_.side).dump());
            dirty_ = true;
            last_status_ = -1;
        } else if (at == clients_.end()) {
            continue;
        } else if (m.kind == Mail::Closed) {
            clients_.erase(at);
        } else {
            on_text(*at, m.text);
        }
    }
}

void Session::broadcast(const json& m) {
    if (clients_.empty()) return;
    const std::string text = m.dump();
    for (Client& c : clients_) c.socket->send_text(text);
}

void Session::say(const std::string& level, const std::string& text) {
    broadcast({{"t", "event"}, {"level", level}, {"text", text}, {"time", world().time()}});
}

void Session::on_text(Client& c, const std::string& raw) {
    json reply = {{"t", "reply"}};
    bool wants_reply = true;
    try {
        const json m = json::parse(raw);
        if (!m.is_object()) refuse("a command is a JSON object");
        wants_reply = m.contains("rid");
        if (wants_reply) reply["rid"] = m["rid"];
        const json extra = command(c, m);
        reply["ok"] = true;
        if (extra.is_object()) reply.update(extra);
    } catch (const std::exception& e) {
        reply["ok"] = false;
        reply["error"] = e.what();
        wants_reply = true;
    }
    if (wants_reply) c.socket->send_text(reply.dump());
}

// --------------------------------------------------------------- commands ----

json Session::command(Client& c, const json& m) {
    const std::string what = text(m, "c");
    sim::World& w = world();

    // Where a click lands: the nearest ribbon under the point.
    const double side = place_.side;
    struct Spot { int edge; double s, d; };
    const auto spot = [&](const char* x = "x", const char* y = "y") {
        Spot at{-1, 0, 0};
        at.edge = w.net.locate({number(m, x), side * number(m, y)}, at.s, at.d, false);
        return at;
    };
    const auto need = [&](bool ok, const char* why) { if (!ok) refuse(why); };
    const auto placed = [&] { items_dirty_ = dirty_ = true; };

    if (what == "scenario") { load(text(m, "id")); return {}; }
    if (what == "reset") {
        if (opened_.is_null()) load(place_.scene.info.id);
        else show(open_place(opened_, place_.scene.info.id));
        return {};
    }
    if (what == "map") {  // a place the browser has downloaded, or a file the player has kept
        const auto doc = m.find("spec");
        need(doc != m.end() && doc->is_object(), "there is no map in that message");
        Place p = open_place(*doc);
        if (m.contains("check") && flag(m, "check")) {  // only: can this be driven on?
            const sim::Network& q = p.scene.world->net;
            return {{"streets", std::count_if(q.edges.begin(), q.edges.end(), [](const sim::Edge& e) { return !e.connector; })}, {"junctions", q.junctions.size()}};
        }
        opened_ = *doc;
        json out = {{"skipped", p.skipped}, {"notes", p.notes}};
        show(std::move(p));
        out["id"] = place_.scene.info.id;
        return out;
    }
    if (what == "save") return {{"file", save_place(place_)}};
    if (what == "road" || what == "lane" || what == "junction" || what.starts_with("magnet") || what == "removeMagnet" || what.starts_with("dispatch")) {
        json extra = road_command(what, m);
        placed();
        last_status_ = -1;
        return extra;
    }
    if (what == "clear") { w.clear_vehicles(); dirty_ = true; return {}; }
    if (what == "pause") { paused_ = flag(m, "on"); owed_ = 0; last_status_ = -1; return {}; }
    if (what == "step") { paused_ = true; owed_ = 0; step_once(); last_status_ = -1; return {}; }
    if (what == "speed") { speed_ = number_in(m, "x", 0.05, 8); last_status_ = -1; return {}; }

    if (what == "set") {
        const std::string key = text(m, "key");
        if (key == "rain") w.settings.rain = flag(m, "value");
        else if (key == "incidents") w.settings.incidents = flag(m, "value");
        else if (key == "pauseOnOverlap") pause_on_overlap_ = flag(m, "value");
        else if (key == "demand") { w.settings.demand = number_in(m, "value", 0, 4); intensity_ = -1; }
        else if (key == "intensity") { intensity_ = number_in(m, "value", 0, 100); w.settings.demand = demand_at(intensity_); }
        else if (key == "region") need(w.set_region(text(m, "value")), "no such regional mix");
        else if (key == "aggressiveness") w.settings.aggressiveness = number_in(m, "value", 0, 1);
        else if (key == "discipline") w.settings.discipline = number_in(m, "value", 0, 1);
        else refuse("no such setting: " + key);
        last_status_ = -1;
        return {};
    }

    if (what == "probe" || what == "drop") {
        const auto cls = static_cast<sim::VehicleClass>(index_of(m, "cls", sim::kClassCount));
        const Spot at = spot();
        need(at.edge >= 0, "not on a road");
        if (what == "probe") {
            const sim::Pose p = w.net.edges[at.edge].spine.eval(at.s, at.d);
            return {{"free", w.can_drop(cls, at.edge, at.s, at.d)}, {"x", p.p.x}, {"y", side * p.p.y}, {"z", p.z}, {"yaw", side * p.yaw}};
        }
        const uint32_t id = w.drop(cls, at.edge, at.s, at.d);
        need(id != 0, "no room for it there");
        dirty_ = true;
        return {{"id", id}};
    }
    if (what == "obstacle") {
        const std::string kind = text(m, "kind");
        need(kind == "cone" || kind == "barrier", "no such obstacle");
        const sim::Vec2 p{number(m, "x"), side * number(m, "y")};
        double s, d;
        const int edge = w.net.locate(p, s, d, true);
        need(edge >= 0, "not on a road");
        const double yaw = side * number(m, "yaw", side * w.net.edges[edge].spine.eval(s, d).yaw);
        const uint32_t id = w.add_obstacle(kind == "cone" ? sim::ObstacleKind::Cone : sim::ObstacleKind::Barrier, p, yaw, true);
        need(id != 0, "something is already there");
        placed();
        return {{"id", id}};
    }
    if (what == "removeObstacle") { need(w.remove_obstacle(id_of(m)), "that belongs to a closed lane, or has gone"); placed(); return {}; }

    if (what == "zone") {
        const int edge = index_of(m, "edge", w.net.edges.size());
        const uint32_t id = w.add_zone(edge, number(m, "s0"), number(m, "s1"), number(m, "d0"), number(m, "d1"), 30,
                                       sim::mix_preset("balanced"), true);
        need(id != 0, "too small, or not on a street");
        placed();
        return {{"id", id}};
    }
    if (what == "zoneSet" || what == "zoneBurst") {
        sim::SpawnZone* z = w.zone(id_of(m));
        need(z != nullptr, "no such zone");
        if (what == "zoneBurst") { z->burst = std::min(200, z->burst + static_cast<int>(number_in(m, "n", 1, 100))); return {}; }
        // Read everything before changing anything.
        const double rate = m.contains("rate") ? number_in(m, "rate", 0, 600) : z->rate;
        const sim::Mix mix = m.contains("mix") ? mix_of(m["mix"]) : z->mix;
        const bool active = m.contains("active") ? flag(m, "active") : z->active;
        if (mix != z->mix) z->pending_class = -1;
        z->rate = rate; z->mix = mix; z->active = active;
        items_dirty_ = true;
        return {};
    }
    if (what == "removeZone") { need(w.remove_zone(id_of(m)), "no such zone"); placed(); return {}; }
    if (what == "undo") { need(w.undo(), w.undo_depth() ? "traffic is in the way" : "nothing to undo"); placed(); return {}; }
    if (what == "redo") { need(w.redo(), w.redo_depth() ? "traffic is in the way" : "nothing to redo"); placed(); return {}; }

    if (what == "stall") { need(w.toggle_stall(id_of(m)), "that vehicle has left"); dirty_ = true; return {}; }
    if (what == "boost") { need(w.boost(id_of(m)), "that vehicle has left"); return {}; }
    if (what == "remove") { need(w.remove_vehicle(id_of(m)), "that vehicle has left"); dirty_ = true; return {}; }
    if (what == "select") {
        const uint32_t id = id_of(m);
        need(id == 0 || w.find(id), "that vehicle has left");
        c.selected = id;
        last_vehicle_ = -1;
        return {};
    }

    if (what == "signal") {
        sim::Signal& s = w.net.signals[index_of(m, "id", w.net.signals.size())];
        const std::string action = text(m, "action");
        need(s.on, "these lights are switched off");
        const double green = s.phases[s.phase].green * s.time_scale;
        if (action == "next") {  // through amber and all-red, as it would by itself
            s.locked = false;
            s.t = std::max(s.t, green);
        } else if (action == "lock") {
            need(s.t < green, "wait for the next green, then lock it");
            s.locked = true;
        } else if (action == "auto") {
            s.locked = false;
        } else if (action == "times") {
            const double g = number_in(m, "green", 4, 120), y = number_in(m, "yellow", 2, 8);
            const int phase = m.contains("phase") ? index_of(m, "phase", s.phases.size()) : -1;
            sim::JunctionState want = w.junction_state(s.junction);
            for (std::size_t p = 0; p < want.greens.size(); ++p) if (phase < 0 || phase == static_cast<int>(p)) want.greens[p] = g;
            want.yellow = y;
            const std::string no = w.edit_junction(s.junction, want);
            need(no.empty(), no.c_str());
            placed();
        } else {
            refuse("no such signal action: " + action);
        }
        last_status_ = -1;
        return {};
    }
    if (what == "debug") {
        c.debug = flag(m, "on");
        c.debug_all = !m.contains("all") || flag(m, "all");
        last_debug_ = -1;
        return {};
    }
    refuse("no such command: " + what);
}

// Surgery, places and rescues.
json Session::road_command(const std::string& what, const json& m) {
    sim::World& w = world();
    sim::Network& n = w.net;
    const auto need = [&](bool ok, const std::string& why) { if (!ok) refuse(why); };
    const auto on_road = [&](const char* x, const char* y, double& s, double& d) {
        return n.locate({number(m, x), place_.side * number(m, y)}, s, d, false);
    };

    if (what == "road" || what == "lane") {
        const int edge = index_of(m, "edge", n.edges.size()), street = w.street_of(edge);
        need(street >= 0, "that is not a street");
        sim::RoadState r = w.road_state(street);
        if (what == "road") {
            if (m.contains("flow")) {
                const std::string flow = text(m, "flow");
                static const std::pair<const char*, int> names[] = {{"both", 0}, {"along", 1}, {"against", 2}, {"closed", 3}};
                const auto it = std::find_if(std::begin(names), std::end(names), [&](const auto& p) { return flow == p.first; });
                need(it != std::end(names), "no such direction");
                r.flow = it->second;
            }
            if (m.contains("speed")) { const double v = number_in(m, "speed", 0, 130); r.speed = v / 3.6; }
        } else {
            // One lane of the ribbon in use, counted from its left. Closed lanes start at the kerb or in the middle.
            const sim::Edge& e = n.edges[edge];
            const int built = e.reversed ? e.rev : edge, k = built == street ? 0 : 1, lanes = e.lanes;
            int lane = index_of(m, "lane", lanes);
            if (e.reversed) lane = lanes - 1 - lane;
            const bool open = flag(m, "open");
            int &kerb = r.kerb[k], &centre = r.centre[k];
            const int from_left = lane + 1, from_right = lanes - lane;
            if (open) {
                if (from_right <= kerb) kerb = from_right - 1;
                else if (from_left <= centre) centre = from_left - 1;
            } else if (from_right == kerb + 1) ++kerb;
            else if (from_left == centre + 1) ++centre;
            else need(from_right <= kerb || from_left <= centre, "Close the outer lane or the inner lane first.");
        }
        const std::string no = w.edit_road(street, r);
        need(no.empty(), no);
        return {{"street", street}};
    }
    if (what == "junction") {
        const int id = index_of(m, "id", n.junctions.size());
        sim::JunctionState q = w.junction_state(id);
        if (m.contains("lights")) { const bool on = flag(m, "lights"); if (on != q.lights) q.greens.clear(); q.lights = on; }
        if (m.contains("yellow")) q.yellow = number_in(m, "yellow", 2, 8);
        if (m.contains("greens")) {
            need(m["greens"].is_array() && m["greens"].size() == q.greens.size(), "one green time for each phase");
            for (std::size_t k = 0; k < q.greens.size(); ++k) { need(m["greens"][k].is_number(), "green times are numbers"); q.greens[k] = m["greens"][k].get<double>(); }
        }
        const auto toggle = [&](std::vector<int>& in, int x, bool on) {
            std::erase(in, x);
            if (on) in.push_back(x);
            std::sort(in.begin(), in.end());
        };
        if (m.contains("yield")) { q.yields = w.junction_state(id).yields; toggle(q.yields, index_of(m, "yield", n.edges.size()), flag(m, "on")); }
        if (m.contains("ban")) {
            // All paths of this approach to the same street count as one turn.
            const int c = index_of(m, "ban", n.edges.size());
            need(n.edges[c].connector, "that is not a turn");
            for (int x : n.junctions[id].connectors) if (n.edges[x].from == n.edges[c].from && n.edges[x].to == n.edges[c].to) toggle(q.bans, x, flag(m, "on"));
        }
        const std::string no = w.edit_junction(id, q);
        need(no.empty(), no);
        return {};
    }

    static const char* kinds[] = {"stadium", "school", "mall", "office"};
    const auto kind_of = [&] {
        const std::string k = text(m, "kind");
        need(std::any_of(std::begin(kinds), std::end(kinds), [&](const char* x) { return k == x; }), "no such place");
        return k;
    };
    if (what == "magnet") {
        const uint32_t id = w.add_magnet(index_of(m, "edge", n.edges.size()), number(m, "s0"), number(m, "s1"), kind_of(), m.contains("label") ? letters(text(m, "label"), 40) : "",
                                         0.4, 5, true);
        need(id != 0, "It needs 37 m of open street between two junctions.");
        return {{"id", id}};
    }
    if (what == "magnetSet") {
        sim::Magnet* z = w.magnet(id_of(m));
        need(z != nullptr, "no such place");
        const double pull = m.contains("pull") ? number_in(m, "pull", 0, 0.9) : z->pull, pause = m.contains("pause") ? number_in(m, "pause", 0, 10) : z->pause;
        const std::string kind = m.contains("kind") ? kind_of() : z->kind, label = m.contains("label") ? letters(text(m, "label"), 40) : z->label;
        z->pull = pull; z->pause = pause; z->kind = kind; z->label = label;
        return {};
    }
    if (what == "removeMagnet") { need(w.remove_magnet(id_of(m)), "no such place"); return {}; }

    if (what == "dispatch") {
        const std::string kind = text(m, "kind");
        need(kind == "ambulance" || kind == "police", "no such rescue vehicle");
        const auto cls = kind == "police" ? sim::VehicleClass::Police : sim::VehicleClass::Emergency;
        double s0 = 0, d0 = 0, s1 = 0, d1 = 0;
        const int to = on_road("tx", "ty", s1, d1);
        need(to >= 0, "The destination is not on a road.");
        std::string why = "No entrance leads there.";
        uint32_t id = 0;
        if (m.contains("x")) {
            const int from = on_road("x", "y", s0, d0);
            need(from >= 0, "The start is not on a road.");
            id = w.dispatch(cls, from, s0, d0, to, s1, &why);
        } else {  // from the nearest edge of the map
            const sim::Vec2 goal = n.edges[to].spine.eval(s1, 0).p;
            std::vector<std::pair<double, int>> gates;
            for (const auto& z : w.zones()) if (z.entrance && n.edges[z.edge].flow == sim::Flow::Open) gates.push_back({(n.edges[z.edge].spine.eval(0, 0).p - goal).norm(), z.edge});
            std::sort(gates.begin(), gates.end());
            for (const auto& [metres, edge] : gates) if (!id) id = w.dispatch(cls, edge, 6, 0, to, s1, &why);
        }
        need(id != 0, why);
        return {{"id", id}};
    }
    if (what == "dispatchCancel") { need(w.cancel_mission(id_of(m)), "that call is over"); return {}; }
    refuse("no such command: " + what);
}

// ------------------------------------------------------------------- time ----

void Session::step_once() {
    const double t0 = seconds();
    world().tick();
    const double ms = (seconds() - t0) * 1000;
    physics_ms_ += (ms - physics_ms_) * (physics_ms_ > 0 ? 0.03 : 1.0);

    const auto& s = world().stats();
    if (s.crashes > seen_crashes_) {
        seen_crashes_ = s.crashes;
        say("warn", "Collision. A tow truck clears it in 30 s.");
    }
    if (s.overlaps > seen_overlaps_) {
        seen_overlaps_ = s.overlaps;
        const auto& o = world().last_overlap();
        json who = json::array();
        for (uint32_t id : {o.a, o.b}) if (const sim::Vehicle* v = world().find(id)) who.push_back(encode_vehicle(world(), *v, place_.side));
        const json alarm = {{"t", "event"}, {"level", "overlap"}, {"a", o.a}, {"b", o.b}, {"depth", o.depth}, {"time", o.time}, {"state", who},
                            {"text", "Overlap between " + std::to_string(o.a) + " and " + std::to_string(o.b)}};
        std::cerr << "OVERLAP " << alarm.dump() << "\n";
        broadcast(alarm);
        if (pause_on_overlap_) { paused_ = true; owed_ = 0; last_status_ = -1; }
    }
}

void Session::advance(double real) {
    window_real_ += real;
    if (!paused_) {
        owed_ += real * speed_;
        const double until = seconds() + kStepBudget;
        while (owed_ >= sim::kDt && !paused_) {
            step_once();
            owed_ -= sim::kDt;
            window_sim_ += sim::kDt;
            if (seconds() > until) { owed_ = std::min(owed_, sim::kDt); break; }  // cannot keep up: run slower, never in a burst
        }
    }
    if (window_real_ >= 1.0) {
        achieved_ = window_sim_ / window_real_;
        window_real_ = window_sim_ = 0;
    }
}

void Session::publish(double now) {
    if (clients_.empty()) return;
    if ((dirty_ || world().time() != sent_time_) && now - last_snapshot_ >= kSnapshotEvery - 0.002) {
        const std::string bytes = encode_snapshot(world(), epoch_, physics_ms_, place_.side);
        for (Client& c : clients_) c.socket->send_latest(bytes);
        last_snapshot_ = std::max(last_snapshot_ + kSnapshotEvery, now - kSnapshotEvery);  // keep the beat even when a wake-up is late
        sent_time_ = world().time();
        dirty_ = false;
    }
    if (world().road_version() != sent_roads_) {
        sent_roads_ = world().road_version();
        broadcast(encode_roads(world(), place_.side, known_edges_));
        items_dirty_ = true;  // cones may have been set out or taken in
    }
    if (items_dirty_) { broadcast(encode_items(world(), place_.side)); items_dirty_ = false; }
    if (now - last_status_ >= kStatusEvery) {
        const auto& s = world().settings;
        json status = {{"t", "status"}, {"epoch", epoch_}, {"time", world().time()}, {"paused", paused_}, {"speed", speed_}, {"achieved", achieved_},
                   {"physics", physics_ms_}, {"signals", encode_signals(world())}, {"crosswalks", encode_crosswalks(world())}, {"stats", encode_stats(world())},
                   {"settings", {{"demand", s.demand}, {"aggressiveness", s.aggressiveness}, {"discipline", s.discipline}, {"rain", s.rain},
                                 {"incidents", s.incidents}, {"pauseOnOverlap", pause_on_overlap_},
                                 {"intensity", intensity_}, {"region", world().region()}}}};
        status.update(encode_errands(world()));
        broadcast(status);
        last_status_ = now;
    }
    if (now - last_vehicle_ >= kVehicleEvery) {
        for (Client& c : clients_) {
            if (!c.selected) continue;
            const sim::Vehicle* v = world().find(c.selected);
            c.socket->send_text(v ? encode_vehicle(world(), *v, place_.side).dump() : json{{"t", "vehicle"}, {"id", c.selected}, {"gone", true}}.dump());
            if (!v) c.selected = 0;
        }
        last_vehicle_ = now;
    }
    if (now - last_debug_ >= kDebugEvery) {
        std::string all;
        for (Client& c : clients_) {
            if (!c.debug) continue;
            if (c.debug_all) {
                if (all.empty()) all = encode_debug(world(), 0, place_.side).dump();
                c.socket->send_text(all);
            } else {
                c.socket->send_text(encode_debug(world(), c.selected ? c.selected : 0xFFFFFFFFu, place_.side).dump());
            }
        }
        last_debug_ = now;
    }
}

void Session::run() {
    double last = seconds();
    while (!stop_) {
        drain_inbox();
        const double now = seconds();
        // Nobody is looking: hold still rather than heat the room.
        if (clients_.empty()) owed_ = 0;
        else advance(std::min(0.25, now - last));
        last = now;
        publish(seconds());
        if (clients_.empty()) {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait(lock, [&] { return stop_ || !inbox_.empty(); });
        } else {
            rest_for(1.0 / 60 - (seconds() - now));  // commands wait for the next round
        }
    }
}

}  // namespace sandbox
