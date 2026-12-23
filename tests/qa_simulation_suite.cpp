// Headless verification of the engine's guarantees.
//
//   qa_simulation_suite            run everything
//   qa_simulation_suite <text>     run only the tests whose name contains <text>
//
// The collision checker here is deliberately not the engine's: it rebuilds each
// box from the published pose and class dimensions, projects corners instead of
// using the closed form, and compares every pair without a spatial hash.
#include <chrono>
#include <cstdio>
#include <cstring>
#include <functional>
#include <future>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "sandbox/map_json.hpp"
#include "sim_core/map_import.hpp"
#include "sim_core/scenarios.hpp"

using namespace sim;

namespace {

// ------------------------------------------------------ independent checker ----

struct Box { double x[4], y[4], ax[2], ay[2], cx, cy, r, z; };

Box make_box(double cx, double cy, double yaw, double length, double width, double z) {
    Box b{};
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double sx[4] = {1, 1, -1, -1}, sy[4] = {1, -1, -1, 1};
    for (int i = 0; i < 4; ++i) {
        b.x[i] = cx + sx[i] * length / 2 * c - sy[i] * width / 2 * s;
        b.y[i] = cy + sx[i] * length / 2 * s + sy[i] * width / 2 * c;
    }
    b.ax[0] = c; b.ay[0] = s; b.ax[1] = -s; b.ay[1] = c;
    b.cx = cx; b.cy = cy; b.z = z;
    b.r = std::sqrt(length * length + width * width) / 2;
    return b;
}

// Penetration depth, 0 when apart.
double penetration(const Box& a, const Box& b) {
    const double dx = a.cx - b.cx, dy = a.cy - b.cy;
    if (dx * dx + dy * dy > (a.r + b.r) * (a.r + b.r) || std::abs(a.z - b.z) > 3.5) return 0;
    double depth = 1e18;
    for (int k = 0; k < 4; ++k) {
        const Box& src = k < 2 ? a : b;
        const double ux = src.ax[k & 1], uy = src.ay[k & 1];
        double a0 = 1e18, a1 = -1e18, b0 = 1e18, b1 = -1e18;
        for (int i = 0; i < 4; ++i) {
            const double pa = a.x[i] * ux + a.y[i] * uy, pb = b.x[i] * ux + b.y[i] * uy;
            a0 = std::min(a0, pa); a1 = std::max(a1, pa);
            b0 = std::min(b0, pb); b1 = std::max(b1, pb);
        }
        // How far one must be pushed to clear the other, in the cheaper direction.
        const double o = std::min(a1 - b0, b1 - a0);
        if (o <= 0) return 0;
        depth = std::min(depth, o);
    }
    return depth;
}

struct Audit {
    long overlaps = 0, bad_numbers = 0, teleports = 0;
    double worst_depth = 0, worst_jump = 0;
    std::string first;
    std::unordered_map<uint32_t, Pose> last;
    std::vector<Box> boxes;

    void check(const World& w) {
        boxes.clear();
        std::unordered_map<uint32_t, Pose> now;
        now.reserve(w.vehicles().size() * 2);
        for (const Vehicle& v : w.vehicles()) {
            const double all[] = {v.pose.p.x, v.pose.p.y, v.pose.z, v.pose.yaw, v.pose.pitch, v.body_pitch,
                                  v.body_roll, v.v, v.a, v.steer, v.v_lat, v.yaw_rate, v.s, v.d};
            for (double q : all) if (!std::isfinite(q)) { ++bad_numbers; note(w, "non-finite value", v.id, 0, 0); }
            boxes.push_back(make_box(v.pose.p.x, v.pose.p.y, v.pose.yaw, v.spec->length, v.spec->width, v.pose.z));
            const auto it = last.find(v.id);
            if (it != last.end()) {
                const double jump = std::hypot(v.pose.p.x - it->second.p.x, v.pose.p.y - it->second.p.y);
                const double excess = jump - v.spec->v_max * kDt;
                worst_jump = std::max(worst_jump, jump);
                if (excess > 0.02) { ++teleports; note(w, "teleport", v.id, 0, jump); }
            }
            now[v.id] = v.pose;
        }
        const std::size_t nv = boxes.size();
        for (const Obstacle& o : w.obstacles())
            boxes.push_back(make_box(o.obb.c.x, o.obb.c.y, o.yaw, 2 * o.obb.hl, 2 * o.obb.hw, o.obb.z));
        for (std::size_t i = 0; i < nv; ++i)
            for (std::size_t j = i + 1; j < boxes.size(); ++j) {
                const double d = penetration(boxes[i], boxes[j]);
                if (d <= 1e-3) continue;
                ++overlaps;
                worst_depth = std::max(worst_depth, d);
                note(w, "overlap", w.vehicles()[i].id, j < nv ? w.vehicles()[j].id : w.obstacles()[j - nv].id, d);
            }
        last.swap(now);
    }
    void note(const World& w, const char* what, uint32_t a, uint32_t b, double q) {
        if (!first.empty()) return;
        char buf[160];
        std::snprintf(buf, sizeof buf, "%s at t=%.2fs between #%u and #%u (%.4f)", what, w.time(), a, b, q);
        first = buf;
    }
};

// ------------------------------------------------------------- test harness ----

struct Result { bool ok = true; std::string detail; };
#define FORMAT(buf, ...) std::snprintf(buf, sizeof buf, __VA_ARGS__)

struct Test { std::string name; std::function<Result()> run; };

std::vector<std::string> all_scenarios() {
    std::vector<std::string> v;
    for (const auto& s : scenario_list()) v.push_back(s.id);
    return v;
}

// ------------------------------------------ the shared 10,000 tick campaign ----

constexpr int kCampaignTicks = 10000;

struct Run {
    std::string scenario, variant;
    Audit audit;
    Stats stats;
    std::size_t peak = 0;
    std::vector<uint64_t> done_per_minute;
    double worst_stuck = 0;
    uint32_t worst_stuck_id = 0;
};

// A user doing everything at once: the invariants must survive it.
void meddle(World& w, Rng& rng, int tick) {
    if (tick % 37 == 0) {
        const int e = static_cast<int>(rng.uniform() * w.net.edges.size());
        w.drop(static_cast<VehicleClass>(rng.next() % kClassCount), e, rng.range(0, w.net.edges[e].length()), rng.range(-6, 6), rng.range(0, 25));
    }
    if (tick % 211 == 0 && !w.vehicles().empty())
        w.toggle_stall(w.vehicles()[rng.next() % w.vehicles().size()].id);
    if (tick % 97 == 0) {
        const int e = static_cast<int>(rng.uniform() * w.net.edges.size());
        const Pose p = w.net.edges[e].spine.eval(rng.range(0, w.net.edges[e].length()), rng.range(-5, 5));
        w.add_obstacle(rng.next() % 2 ? ObstacleKind::Cone : ObstacleKind::Barrier, p.p, rng.range(-3, 3), true);
    }
    if (tick % 101 == 0) w.undo();
    if (tick % 499 == 0) w.redo();
    if (tick % 1009 == 0) w.settings.rain = !w.settings.rain;
}

Run campaign(const std::string& id, const std::string& variant) {
    Run r;
    r.scenario = id;
    r.variant = variant;
    Scenario sc = make_scenario(id, variant == "normal" ? 11 : 29);
    World& w = *sc.world;
    Rng rng(77);
    if (variant == "heavy") { w.settings.demand = 2.0; w.settings.aggressiveness = 0.9; }
    if (variant == "chaos") { w.settings.demand = 1.5; w.settings.aggressiveness = 1.0; w.settings.incidents = true; }
    uint64_t last_done = 0;
    for (int t = 1; t <= kCampaignTicks; ++t) {
        if (variant == "chaos") meddle(w, rng, t);
        w.tick();
        r.audit.check(w);
        r.peak = std::max(r.peak, w.vehicles().size());
        for (const Vehicle& v : w.vehicles())
            if (v.stuck_time > r.worst_stuck) { r.worst_stuck = v.stuck_time; r.worst_stuck_id = v.id; }
        if (t % 3600 == 0 || t == kCampaignTicks) { r.done_per_minute.push_back(w.stats().completed - last_done); last_done = w.stats().completed; }
    }
    r.stats = w.stats();
    return r;
}

const std::vector<Run>& campaigns() {
    static const std::vector<Run> runs = [] {
        std::vector<std::future<Run>> f;
        for (const char* variant : {"normal", "heavy", "chaos"})
            for (const std::string& id : all_scenarios())
                f.push_back(std::async(std::launch::async, campaign, id, std::string(variant)));
        std::vector<Run> out;
        for (auto& x : f) out.push_back(x.get());
        std::printf("\n    %-12s %-7s %6s %6s %7s %7s %8s %8s %7s\n", "scenario", "variant", "peak", "done", "km/h",
                    "overlap", "refused", "assists", "stuck");
        for (const Run& r : out)
            std::printf("    %-12s %-7s %6zu %6llu %7.1f %7ld %8llu %8llu %6.0fs\n", r.scenario.c_str(), r.variant.c_str(), r.peak,
                        static_cast<unsigned long long>(r.stats.completed), r.stats.mean_speed * 3.6, r.audit.overlaps,
                        static_cast<unsigned long long>(r.stats.interventions), static_cast<unsigned long long>(r.stats.assists), r.worst_stuck);
        std::printf("\n");
        return out;
    }();
    return runs;
}

// -------------------------------------------------------------------- tests ----

Result checker_detects_overlap() {
    // A checker that cannot fail proves nothing.
    const Box car = make_box(0, 0, 0.3, 4.4, 1.8, 0);
    const bool deep = penetration(car, make_box(1, 0.5, 1.2, 4.4, 1.8, 0)) > 0.1;
    const bool corner = penetration(make_box(0, 0, 0, 4, 2, 0), make_box(2.6, 1.6, kPi / 4, 2, 2, 0)) > 0.1;
    const bool apart = penetration(make_box(0, 0, 0, 4, 2, 0), make_box(0, 2.001, 0, 4, 2, 0)) == 0;
    const bool diagonal = penetration(make_box(0, 0, 0, 4, 2, 0), make_box(3.3, 2.3, kPi / 4, 2, 2, 0)) == 0;  // AABBs overlap, boxes do not
    const bool bridge = penetration(car, make_box(0, 0, 0, 4.4, 1.8, 5)) == 0;
    // And it must agree with the engine's own SAT on random pairs.
    Rng rng(5);
    int disagree = 0;
    for (int i = 0; i < 200000; ++i) {
        const double ya = rng.range(-4, 4), yb = rng.range(-4, 4), x = rng.range(-7, 7), y = rng.range(-7, 7);
        const double la = rng.range(0.4, 11), wa = rng.range(0.4, 2.6), lb = rng.range(0.4, 11), wb = rng.range(0.4, 2.6);
        const double mine = penetration(make_box(0, 0, ya, la, wa, 0), make_box(x, y, yb, lb, wb, 0));
        const SatResult s = obb_sat({{0, 0}, heading(ya), la / 2, wa / 2, 0}, {{x, y}, heading(yb), lb / 2, wb / 2, 0});
        if (std::abs(mine - (s.overlap ? s.depth : 0)) > 1e-6) ++disagree;
        // The MTV must really separate the pair.
        if (s.overlap) {
            const Vec2 m = s.normal * (s.depth + 1e-6);
            if (penetration(make_box(m.x, m.y, ya, la, wa, 0), make_box(x, y, yb, lb, wb, 0)) > 1e-5) ++disagree;
        }
    }
    char b[160];
    FORMAT(b, "planted overlaps found=%s, clear pairs clean=%s, SAT disagreements in 200k pairs=%d", deep && corner ? "yes" : "NO",
           apart && diagonal && bridge ? "yes" : "NO", disagree);
    return {deep && corner && apart && diagonal && bridge && disagree == 0, b};
}

Result zero_overlap_all_scenarios() {
    long overlaps = 0, engine = 0, ticks = 0;
    std::string first;
    for (const Run& r : campaigns()) {
        overlaps += r.audit.overlaps;
        engine += static_cast<long>(r.stats.overlaps);
        ticks += kCampaignTicks;
        if (first.empty() && r.audit.overlaps) first = "; first: " + r.scenario + "/" + r.variant + " " + r.audit.first;
    }
    char b[320];
    FORMAT(b, "illegal_obb_overlaps=%ld (engine watchdog: %ld) over %ld ticks, 7 scenarios x normal/heavy/chaos%s", overlaps, engine, ticks, first.c_str());
    return {overlaps == 0 && engine == 0, b};
}

Result numerical_stability() {
    long bad = 0, jumps = 0;
    double worst = 0;
    std::string first;
    for (const Run& r : campaigns()) {
        bad += r.audit.bad_numbers;
        jumps += r.audit.teleports;
        worst = std::max(worst, r.audit.worst_jump);
        if (first.empty() && (r.audit.bad_numbers || r.audit.teleports)) first = "; " + r.scenario + " " + r.audit.first;
    }
    char b[256];
    FORMAT(b, "non-finite values=%ld, teleports=%ld, largest single-tick move=%.3f m%s", bad, jumps, worst, first.c_str());
    return {bad == 0 && jumps == 0, b};
}

Result sublane_multi_vehicle_width() {
    // One straight 3.5 m lane, motorbikes and cars. In a single run it is chance whether
    // a rider ever catches up with a slower car, so that is counted over eight of them.
    // Everything else has to hold in each.
    Audit a;
    long all = 0, least = 1L << 30, mixed = 0;
    int most = 0, narrowest = 99;
    for (int seed = 1; seed <= 8; ++seed) {
        World w(seed);
        const int road = w.net.add_line({0, 0}, {400, 0}, 1, 3.5, 12);
        w.start();
        w.add_entrance(road, 70, {0.8, 0.2, 0, 0, 0, 0});
        long pairs = 0;
        int widest = 0;
        for (int t = 0; t < 7200; ++t) {
            w.tick();
            a.check(w);
            const auto& vs = w.vehicles();
            for (std::size_t i = 0; i < vs.size(); ++i) {
                int abreast = 1;
                for (std::size_t j = 0; j < vs.size(); ++j) {
                    if (i == j || std::abs(vs[i].s - vs[j].s) >= std::min(vs[i].spec->length, vs[j].spec->length)) continue;
                    ++abreast;
                    if (j > i) { ++pairs; if (vs[i].cls != vs[j].cls) ++mixed; }
                }
                widest = std::max(widest, abreast);
            }
        }
        all += pairs;
        least = std::min(least, pairs);
        most = std::max(most, widest);
        narrowest = std::min(narrowest, widest);
    }
    char b[240];
    FORMAT(b, "8 seeds, side-by-side pair-ticks in one 3.5 m lane=%ld (never below %ld in a run; motorbike beside car: %ld), most abreast=%d, overlaps=%ld", all, least, mixed, most, a.overlaps);
    return {least > 100 && mixed > 1000 && narrowest >= 2 && a.overlaps == 0, b};
}

Result obstacle_lateral_avoidance() {
    // Two lanes, the right one blocked by barriers; nothing is told to change lane.
    const auto run = [](bool blocked, Audit& a, int& touched_line, double& max_shift) {
        World w(4);
        const int road = w.net.add_line({0, 0}, {420, 0}, 2, 3.5, 13);
        w.start();
        if (blocked) for (double y : {-2.8, -0.9}) w.add_obstacle(ObstacleKind::Barrier, {200, y}, 0);
        w.add_entrance(road, 22, {0.25, 0.55, 0.1, 0.05, 0.05, 0});
        for (int t = 0; t < 10800; ++t) {
            w.tick();
            a.check(w);
            for (const Vehicle& v : w.vehicles())
                if (std::abs(v.pose.p.x - 200) < 0.4) { ++touched_line; max_shift = std::max(max_shift, v.pose.p.y); }
        }
        return w.stats().completed;
    };
    Audit a0, a1;
    int n0 = 0, n1 = 0;
    double s0 = -9, s1 = -9;
    const auto open = run(false, a0, n0, s0), blocked = run(true, a1, n1, s1);
    char b[220];
    FORMAT(b, "trips in 180 s: open road=%llu, half blocked=%llu (%.0f%%), overlaps=%ld", static_cast<unsigned long long>(open),
           static_cast<unsigned long long>(blocked), 100.0 * blocked / open, a0.overlaps + a1.overlaps);
    return {n1 > 0 && blocked * 10 >= open * 8 && a0.overlaps + a1.overlaps == 0, b};
}

Result spawn_zone_safety() {
    World w(6);
    const int road = w.net.add_line({0, 0}, {300, 0}, 3, 3.5, 13);
    w.start();
    const Mix mix{0.5, 0.3, 0.2, 0, 0, 0};
    const double s0 = 100, s1 = 140, d0 = -5.0, d1 = 3.0;
    const uint32_t id = w.add_zone(road, s0, s1, d0, d1, 400, mix, true);
    w.zone(id)->burst = 30;
    Audit a;
    uint32_t seen = 0;
    long outside = 0, born = 0;
    std::array<long, kClassCount> count{};
    for (int t = 0; t < 14400; ++t) {
        w.tick();
        a.check(w);
        // Ids are issued in order, so new vehicles are those above the last id.
        for (const Vehicle& v : w.vehicles()) {
            if (v.id <= seen || v.id <= id) continue;
            seen = v.id;
            ++born;
            ++count[static_cast<std::size_t>(v.cls)];
            // It has moved for at most one tick.
            const double slack = v.v * kDt + 1e-6;
            if (v.s - v.half_length() < s0 - slack || v.s + v.half_length() > s1 + slack ||
                v.d - v.half_width() < d0 - slack || v.d + v.half_width() > d1 + slack) ++outside;
        }
    }
    double err = 0;
    for (int c = 0; c < kClassCount; ++c) err = std::max(err, std::abs(static_cast<double>(count[c]) / std::max(1L, born) - mix[c]));
    char b[220];
    FORMAT(b, "born=%ld, outside zone=%ld, mix bike/car/van=%.2f/%.2f/%.2f (asked 0.50/0.30/0.20), overlaps=%ld", born, outside,
           static_cast<double>(count[0]) / born, static_cast<double>(count[1]) / born, static_cast<double>(count[2]) / born, a.overlaps);
    return {born > 200 && outside == 0 && err < 0.07 && a.overlaps == 0, b};
}

Result intersection_throughput_no_deadlock() {
    // Ten simulated minutes under twice the normal demand.
    struct Out { std::string id; std::vector<uint64_t> per_minute; double stuck; uint64_t assists; };
    std::vector<std::future<Out>> f;
    for (const char* id : {"rush_hour", "roundabout", "t_junction", "sandbox", "boulevard", "emergency"})
        f.push_back(std::async(std::launch::async, [id] {
            Scenario sc = make_scenario(id, 5);
            World& w = *sc.world;
            w.settings.demand = 2.0;
            Out o{id, {}, 0, 0};
            uint64_t last = 0;
            for (int t = 1; t <= 36000; ++t) {
                w.tick();
                for (const Vehicle& v : w.vehicles()) o.stuck = std::max(o.stuck, v.stuck_time);
                if (t % 3600 == 0) { o.per_minute.push_back(w.stats().completed - last); last = w.stats().completed; }
            }
            o.assists = w.stats().assists;
            return o;
        }));
    bool ok = true;
    std::string text;
    for (auto& x : f) {
        const Out o = x.get();
        uint64_t low = ~0ull, late = 0, early = 0;
        for (std::size_t m = 1; m < o.per_minute.size(); ++m) {
            low = std::min(low, o.per_minute[m]);
            (m <= 4 ? early : late) += o.per_minute[m];
        }
        const double e = early / 4.0, l = late / static_cast<double>(o.per_minute.size() - 5);
        // Never a dead minute, no decay over time, and nobody abandoned.
        const bool good = low > 0 && l > 0.7 * e && o.stuck < 45;
        ok &= good;
        char b[200];
        FORMAT(b, "\n        %-11s %5.1f veh/min early, %5.1f late, worst minute %llu, longest unexplained stop %.0f s, assists %llu%s", o.id.c_str(), e, l,
               static_cast<unsigned long long>(low), o.stuck, static_cast<unsigned long long>(o.assists), good ? "" : "  <-- FAIL");
        text += b;
    }
    return {ok, "10 min at double demand" + text};
}

Result determinism() {
    const auto digest = [] {
        Scenario sc = make_scenario("rush_hour", 9);
        for (int t = 0; t < 4000; ++t) sc.world->tick();
        uint64_t h = 1469598103934665603ull;
        for (const Vehicle& v : sc.world->vehicles())
            for (double q : {v.pose.p.x, v.pose.p.y, v.v, v.steer}) {
                uint64_t bits;
                std::memcpy(&bits, &q, 8);
                h = (h ^ bits) * 1099511628211ull;
            }
        return h;
    };
    auto a = std::async(std::launch::async, digest), c = std::async(std::launch::async, digest);
    const uint64_t x = a.get(), y = c.get();
    char b[100];
    FORMAT(b, "state digest after 4000 ticks: %016llx / %016llx", static_cast<unsigned long long>(x), static_cast<unsigned long long>(y));
    return {x == y, b};
}

Result emergency_corridor() {
    // The same road with and without a siren: does the queue really open up?
    const auto run = [](bool siren) {
        World w(8);
        const int road = w.net.add_line({0, 0}, {900, 0}, 2, 3.5, 11);
        w.start();
        w.add_entrance(road, 34, {0, 0.8, 0.2, 0, 0, 0});
        for (int t = 0; t < 5400; ++t) w.tick();
        uint32_t id = 0;
        double t0 = w.time();
        for (int t = 0; t < 1200 && !id; ++t) {
            id = w.drop(siren ? VehicleClass::Emergency : VehicleClass::Van, road, 4, 1.75, 9);
            if (!id) w.tick();
            t0 = w.time();
        }
        while (w.find(id) && w.time() < t0 + 240) w.tick();
        return w.time() - t0;
    };
    auto a = std::async(std::launch::async, run, true), b = std::async(std::launch::async, run, false);
    const double with = a.get(), without = b.get();
    char buf[140];
    FORMAT(buf, "900 m through traffic: ambulance %.0f s, ordinary van %.0f s", with, without);
    return {with < without * 0.85, buf};
}

Result undo_redo() {
    World w(2);
    const int road = w.net.add_line({0, 0}, {200, 0}, 2, 3.5, 13);
    w.start();
    const bool empty = !w.undo() && !w.redo();
    const uint32_t cone = w.add_obstacle(ObstacleKind::Cone, {50, 0}, 0, true);
    const uint32_t zone = w.add_zone(road, 80, 120, -3, 3, 10, mix_preset("balanced"), true);
    const bool made = cone && zone && w.obstacles().size() == 1 && w.zones().size() == 1;
    const bool undone = w.undo() && w.zones().empty() && w.undo() && w.obstacles().empty();
    const bool redone = w.redo() && w.obstacles().size() == 1 && w.redo() && w.zone(zone);
    const bool removed = w.remove_obstacle(cone) && w.obstacles().empty() && w.undo() && w.obstacles().size() == 1;
    // Undoing a removal must not put a cone inside a car that has moved there.
    w.remove_obstacle(cone);
    w.drop(VehicleClass::Car, road, 50, 0);
    const bool refused = !w.undo() && w.obstacles().empty();
    char b[140];
    FORMAT(b, "empty=%d made=%d undone=%d redone=%d removal=%d refuses occupied spot=%d", empty, made, undone, redone, removed, refused);
    return {empty && made && undone && redone && removed && refused, b};
}

Result performance_budget() {
    // The open sandbox filled to more than 300 vehicles, on one thread.
    Scenario sc = make_scenario("sandbox", 21);
    World& w = *sc.world;
    w.settings.demand = 4;
    Rng rng(1);
    for (int t = 0; t < 40000 && w.vehicles().size() < 330; ++t) {
        for (int k = 0; k < 4; ++k) {
            const Edge& e = w.net.edges[static_cast<std::size_t>(rng.uniform() * w.net.edges.size())];
            if (!e.connector) w.drop(static_cast<VehicleClass>(rng.next() % 5), e.id, rng.range(8, e.length() - 25), e.lane_center(static_cast<int>(rng.next() % e.lanes)), 3);
        }
        w.tick();
    }
    using clock = std::chrono::steady_clock;
    double total = 0, worst = 0, vehicles = 0;
    std::size_t least = 100000;
    constexpr int n = 3000;
    for (int t = 0; t < n; ++t) {
        const auto a = clock::now();
        w.tick();
        const double ms = std::chrono::duration<double, std::milli>(clock::now() - a).count();
        total += ms;
        worst = std::max(worst, ms);
        vehicles += static_cast<double>(w.vehicles().size());
        least = std::min(least, w.vehicles().size());
        for (int k = 0; k < 8 && w.vehicles().size() < 320; ++k) {
            const Edge& e = w.net.edges[static_cast<std::size_t>(rng.uniform() * w.net.edges.size())];
            if (!e.connector) w.drop(static_cast<VehicleClass>(rng.next() % 5), e.id, rng.range(8, e.length() - 25), e.lane_center(static_cast<int>(rng.next() % e.lanes)), 3);
        }
    }
    char b[200];
    FORMAT(b, "%.0f vehicles on average (never below %zu): mean tick %.3f ms, worst %.3f ms (budget 4 ms)", vehicles / n, least, total / n, worst);
    return {least >= 300 && total / n < 4.0, b};
}

// ------------------------------------------------------- real places from OSM ----

const std::vector<std::string>& presets() {
    static const std::vector<std::string> ids = {"hcmc", "shibuya", "berlin"};
    return ids;
}

// The same files the page offers offline, found from the repository or a build folder in it.
Scenario load_place(const std::string& file, uint64_t seed, ImportReport* report = nullptr) {
    for (const char* up : {"", "../", "../../"}) {
        const std::string path = up + file;
        if (FILE* f = std::fopen(path.c_str(), "rb")) {
            std::fclose(f);
            return import_map(sandbox::parse_map(sandbox::load_json(path)), seed, report);
        }
    }
    throw std::runtime_error(file + " not found; run this from the repository");
}
Scenario load_preset(const std::string& id, uint64_t seed, ImportReport* report = nullptr) { return load_place("data/osm/" + id + ".json", seed, report); }

// Runs f(preset) for all of them side by side and joins what they say.
Result each_preset(const std::function<Result(const std::string&)>& f) {
    std::vector<std::future<Result>> jobs;
    for (const std::string& id : presets()) jobs.push_back(std::async(std::launch::async, f, id));
    Result all;
    for (std::size_t k = 0; k < jobs.size(); ++k) {
        Result r;
        try { r = jobs[k].get(); } catch (const std::exception& e) { r = {false, std::string("threw: ") + e.what()}; }
        all.ok = all.ok && r.ok;
        all.detail += (k ? "\n        " : "") + presets()[k] + (r.ok ? ": " : " FAILED: ") + r.detail;
    }
    return all;
}

// How far a turn's centre line runs into a street of the same junction that it neither
// comes from nor leads to, measured from that street's end at the junction.
double cuts_into_street(const Network& n, const Edge& turn) {
    double deepest = 0;
    for (const Edge& e : n.edges) {
        const bool ends = e.end_junction == turn.junction, starts = e.start_junction == turn.junction;
        if (e.connector || e.id == turn.from || e.id == turn.to || (!ends && !starts)) continue;
        for (double s = 0; s <= turn.length(); s += 0.5) {
            const Pose p = turn.spine.eval(s, 0);
            const Vec2 q = e.spine.project(p.p);
            if (q.x <= 0 || q.x >= e.length() || std::abs(q.y) > e.width / 2 - 0.5 || std::abs(e.spine.eval(q.x, 0).z - p.z) > 2.5) continue;
            deepest = std::max(deepest, std::min(starts ? q.x : 1e9, ends ? e.length() - q.x : 1e9));
        }
    }
    return deepest;
}

Result osm_import_graph_sanity() {
    return each_preset([](const std::string& id) -> Result {
        ImportReport rep;
        Scenario sc = load_preset(id, 1, &rep);
        const Network& n = sc.world->net;
        constexpr double R = 350;
        double shortest = 1e9, gap = 0, kink = 0, spill = 0, out = 0, cut = 0;
        int bad_width = 0, exits = 0, entries = 0, far_portals = 0, unreachable = 0, streets = 0;
        for (const Edge& e : n.edges) {
            if (!e.connector) { ++streets; shortest = std::min(shortest, e.length()); }
            else cut = std::max(cut, cuts_into_street(n, e));
            if (!std::isfinite(e.width) || e.lanes < 1 || e.lane_width() < 2.4 || e.lane_width() > 5.5) ++bad_width;
            for (double s = 0; s <= e.length(); s += 1) {
                double lo, hi;
                e.bounds(s, lo, hi);
                if (!(hi - lo > 2.4) || !std::isfinite(hi - lo)) ++bad_width;
                out = std::max(out, e.spine.eval(s, 0).p.norm() - R);
            }
            // Where one ribbon hands over to the next, both must be in the same place,
            // point the same way, and the narrower must lie inside the wider.
            for (const Link& l : e.links) {
                const Edge& to = n.edges[l.to];
                const Pose a = e.spine.eval(e.length(), l.offset), b = to.spine.eval(0, 0);
                gap = std::max({gap, (a.p - b.p).norm(), std::abs(a.z - b.z)});
                kink = std::max(kink, std::abs(wrap_angle(a.yaw - b.yaw)));
                spill = std::max(spill, std::abs(l.offset) + std::min(e.width, to.width) / 2 - std::max(e.width, to.width) / 2);
            }
            if (e.links.empty()) { ++exits; if (e.spine.eval(e.length(), 0).p.norm() < R - 45) ++far_portals; }
        }
        for (const SpawnZone& z : sc.world->zones()) {
            if (!z.entrance) continue;
            ++entries;
            if (n.edges[z.edge].spine.eval(0, 0).p.norm() < R - 45) ++far_portals;
            // A street that only cuts through the edge of the circle is its own way out.
            if (std::none_of(n.sinks().begin(), n.sinks().end(), [&](int s) { return s == z.edge || n.next_link(z.edge, s) >= 0; })) ++unreachable;
        }
        const std::size_t trapped = n.stranded().size();
        char b[480];
        FORMAT(b, "%d streets, %d junctions, %d signals, %d entries, %d exits; shortest street %.1f m, worst joint %.3f m / %.3f rad, bad widths=%d, "
                  "portals not at the rim=%d, entries without a route=%d, streets without a way out=%zu, widest overhang %.2f m, beyond the circle by %.1f m, turns cut %.1f m into other streets",
               streets, rep.junctions, rep.signals, entries, exits, shortest, gap, kink, bad_width, far_portals, unreachable, trapped, std::max(0.0, spill), std::max(0.0, out), cut);
        return {shortest >= 3.0 && gap < 0.05 && kink < 0.05 && spill < 0.05 && bad_width == 0 && far_portals == 0 && unreachable == 0 && trapped == 0 &&
                    entries >= 3 && exits >= 3 && streets >= 20 && out < 12 && cut < 2.5, b};  // half a wide carriageway may lie outside
    });
}

struct Drive { Audit audit; Stats stats; std::size_t peak = 0; uint64_t least_per_minute = 1u << 30; double worst_stuck = 0; };

// Runs a while and watches; `act` may interfere before each tick.
void drive(World& w, int ticks, Drive& d, const std::function<void(int)>& act = {}) {
    uint64_t last = w.stats().completed;
    for (int t = 1; t <= ticks; ++t) {
        if (act) act(t);
        w.tick();
        d.audit.check(w);
        d.peak = std::max(d.peak, w.vehicles().size());
        for (const Vehicle& v : w.vehicles()) d.worst_stuck = std::max(d.worst_stuck, v.stuck_time);
        if (t % 3600 == 0) {
            if (t > 3600) d.least_per_minute = std::min(d.least_per_minute, w.stats().completed - last);
            last = w.stats().completed;
        }
    }
    d.stats = w.stats();
}
bool clean(const Drive& d) { return d.audit.overlaps == 0 && d.stats.overlaps == 0 && d.audit.bad_numbers == 0 && d.audit.teleports == 0; }

Result osm_zero_overlap_all_presets() {
    return each_preset([](const std::string& id) -> Result {
        // Rush hour as the intensity slider sets it, and everything at once.
        auto chaos = std::async(std::launch::async, [&] {
            Scenario sc = load_preset(id, 5);
            World& w = *sc.world;
            w.settings.demand = 2.6;
            w.settings.aggressiveness = 0.9;
            w.settings.incidents = true;
            Rng rng(77);
            Drive d;
            drive(w, 10000, d, [&](int t) { meddle(w, rng, t); });
            return d;
        });
        Scenario sc = load_preset(id, 11);
        sc.world->settings.demand = 1.8;
        Drive d;
        drive(*sc.world, 10800, d);
        const Drive c = chaos.get();
        char b[360];
        FORMAT(b, "rush hour 10800 ticks: illegal_obb_overlaps=%ld, non-finite=%ld, teleports=%ld, peak %zu vehicles, %llu trips, at least %llu per minute; "
                  "chaos 10000 ticks: overlaps=%ld, teleports=%ld, peak %zu%s%s",
               d.audit.overlaps, d.audit.bad_numbers, d.audit.teleports, d.peak, static_cast<unsigned long long>(d.stats.completed),
               static_cast<unsigned long long>(d.least_per_minute), c.audit.overlaps, c.audit.teleports, c.peak, d.audit.first.empty() ? "" : "; first: ",
               (d.audit.first.empty() ? c.audit.first : d.audit.first).c_str());
        return {clean(d) && clean(c) && d.least_per_minute > 5, b};
    });
}

// A small roundabout with eleven ways in, twelve ways out and no lights: Công
// trường Cộng Hòa. This is where turn-taking either works or seizes up.
Result roundabout_no_gridlock() {
    const auto on_ring = [](const World& w, const Vehicle& v) {
        const Edge& e = w.net.edges[v.edge];
        return e.ring || (e.connector && w.net.edges[e.from].ring && w.net.edges[e.to].ring);
    };
    struct Rush { std::string name; Drive d; std::vector<uint64_t> per_minute; double frozen = 0; };
    // Up to twice the traffic it can take, for eight minutes.
    const auto rush = [&](const char* mix, double demand, uint64_t seed) {
        Scenario sc = load_place("tests/data/cong_hoa.json", seed);
        World& w = *sc.world;
        w.set_region(mix);
        w.settings.demand = demand;
        Rush r{mix, {}, {}, 0};
        uint64_t last = 0;
        int still = 0;
        drive(w, 28800, r.d, [&](int t) {
            int all = 0, moving = 0;
            for (const Vehicle& v : w.vehicles()) if (on_ring(w, v)) { ++all; moving += v.v > 0.5; }
            still = all > 5 && moving * 10 < all ? still + 1 : 0;  // nine out of ten stand
            r.frozen = std::max(r.frozen, still / 60.0);
            if (t % 3600 == 0) { r.per_minute.push_back(w.stats().completed - last); last = w.stats().completed; }
        });
        return r;
    };
    // As many vehicles on the ring as fit, all in each other's way. Everybody gets out.
    struct Packed { Drive d; int vehicles = 0; double empty = 0; };
    const auto packed = [&](uint64_t seed) {
        Scenario sc = load_place("tests/data/cong_hoa.json", seed);
        World& w = *sc.world;
        w.settings.demand = 0;
        std::vector<int> ring;
        for (const Edge& e : w.net.edges) if (e.ring && !e.connector) ring.push_back(e.id);
        Rng rng(seed * 77);
        Packed p;
        for (int k = 0; k < 40000; ++k) {
            const Edge& e = w.net.edges[ring[static_cast<std::size_t>(rng.uniform() * ring.size())]];
            const double u = rng.uniform();
            const VehicleClass cls = u < 0.6 ? VehicleClass::Motorbike : u < 0.95 ? VehicleClass::Car : VehicleClass::Bus;
            if (w.drop(cls, e.id, rng.uniform() * e.length(), (rng.uniform() - 0.5) * e.width)) ++p.vehicles;
        }
        while (!w.vehicles().empty() && p.empty < 300) {
            drive(w, 60, p.d);
            p.empty += 1;
            if (std::none_of(w.vehicles().begin(), w.vehicles().end(), [&](const Vehicle& v) { return on_ring(w, v); })) break;
        }
        return p;
    };
    std::vector<std::future<Packed>> packs;
    for (uint64_t s : {1, 2, 3}) packs.push_back(std::async(std::launch::async, packed, s));
    std::vector<std::future<Rush>> rushes;
    rushes.push_back(std::async(std::launch::async, rush, "motorbikes", 1.0, 1));
    rushes.push_back(std::async(std::launch::async, rush, "motorbikes", 1.8, 2));
    rushes.push_back(std::async(std::launch::async, rush, "", 1.4, 3));
    Result all;
    all.detail = "11 ways in, 12 out, no lights";
    for (auto& f : rushes) {
        const Rush r = f.get();
        uint64_t late = 0, low = ~0ull;
        for (std::size_t m = 4; m < r.per_minute.size(); ++m) { late += r.per_minute[m]; low = std::min(low, r.per_minute[m]); }
        const double mean = static_cast<double>(late) / (r.per_minute.size() - 4);
        const bool good = clean(r.d) && mean > (r.name.empty() ? 35 : 50) && low > 20 && r.frozen < 5;
        all.ok &= good;
        char b[300];
        FORMAT(b, "\n        8 min of rush hour, %-11s: %.0f trips a minute after the first four, worst minute %llu, ring at a standstill for %.0f s at most, overlaps=%ld%s",
               r.name.empty() ? "mostly cars" : r.name.c_str(), mean, static_cast<unsigned long long>(low), r.frozen, r.d.audit.overlaps, good ? "" : "  <-- FAIL");
        all.detail += b;
    }
    for (auto& f : packs) {
        const Packed p = f.get();
        const bool good = clean(p.d) && p.vehicles > 60 && p.empty < 240;
        all.ok &= good;
        char b[200];
        FORMAT(b, "\n        packed with %d vehicles: empty after %.0f s, overlaps=%ld%s", p.vehicles, p.empty, p.d.audit.overlaps, good ? "" : "  <-- FAIL");
        all.detail += b;
    }
    return all;
}

// The same roundabout from the side streets' point of view. With more traffic than
// it can take there are queues, but they keep moving on: nobody is forgotten, and
// nobody stands in the way of others who stand in his.
Result side_streets_get_their_turn() {
    Result all;
    // Lanes of oncoming traffic lie beside each other, not on top of each other.
    int grazes = 0;
    {
        Scenario sc = load_place("tests/data/cong_hoa.json", 1);
        const Network& n = sc.world->net;
        for (const Edge& c : n.edges) {
            if (!c.connector || c.circle >= 0 || n.edges[c.from].ring || n.edges[c.to].ring) continue;
            for (const Edge& o : n.edges) {
                if (o.connector || o.ring || o.id == c.from || o.id == c.to) continue;
                double worst = 0;
                bool alongside = true;
                for (double s = 0; s <= c.length() && alongside; s += 1.0) {
                    const Pose p = c.spine.eval(s, 0);
                    const double x = o.spine.project(p.p).x;
                    const Pose q = o.spine.eval(x, 0);
                    const Vec2 d = q.p - p.p;
                    const double over = (c.width + o.width) / 2 - d.norm();
                    if (over <= 0 || std::abs(d.dot(heading(q.yaw))) > 0.5 || std::abs(p.z - q.z) > 2) continue;
                    // Coming the other way, and not across.
                    alongside = over <= 0.6 && heading(p.yaw).dot(heading(q.yaw)) < -0.94;
                    double l0, h0, l1, h1;
                    c.bounds(s, l0, h0);
                    o.bounds(x, l1, h1);
                    const double side = d.dot(heading(p.yaw).right());
                    worst = std::max(worst, side < 0 ? side - l0 - l1 : h0 + h1 - side);
                }
                if (alongside && worst > 0.05) ++grazes;
            }
        }
    }
    all.ok = grazes == 0;
    char b[300];
    FORMAT(b, "paths that lie over oncoming lanes: %d", grazes);
    all.detail = b;

    struct Run { Drive d; std::vector<double> waits; double on_ring = 0; };
    const auto run = [](const char* mix, double demand, uint64_t seed) {
        Scenario sc = load_place("tests/data/cong_hoa.json", seed);
        World& w = *sc.world;
        w.set_region(mix);
        w.settings.demand = demand;
        struct Stand { int now = 0, most = 0, ring = 0; };
        std::map<uint32_t, Stand> stands;
        Run r;
        int longest = 0;
        drive(w, 36000, r.d, [&](int) {
            for (const Vehicle& v : w.vehicles()) {
                Stand& s = stands[v.id];
                s.now = v.v < 0.3 ? s.now + 1 : 0;
                s.most = std::max(s.most, s.now);
                s.ring = w.net.edges[v.edge].circle >= 0 && v.v < 0.15 ? s.ring + 1 : 0;
                longest = std::max(longest, s.ring);
            }
        });
        r.on_ring = longest / 60.0;
        for (const auto& [id, s] : stands) r.waits.push_back(s.most / 60.0);
        return r;
    };
    struct Mix { const char* name; double demand, trips, wait; };
    for (const Mix& m : {Mix{"", 1.4, 470, 240}, Mix{"motorbikes", 1.8, 780, 215}}) {
        std::vector<std::future<Run>> runs;
        for (uint64_t s : {1, 2, 3}) runs.push_back(std::async(std::launch::async, run, m.name, m.demand, s));
        std::vector<double> waits;
        double trips = 0, ring = 0;
        long overlaps = 0;
        bool good = true;
        for (auto& f : runs) {
            const Run r = f.get();
            good &= clean(r.d);
            overlaps += r.d.audit.overlaps;
            trips += r.d.stats.completed / 3.0;
            ring = std::max(ring, r.on_ring);
            waits.insert(waits.end(), r.waits.begin(), r.waits.end());
        }
        std::sort(waits.begin(), waits.end());
        const auto part = [&](double q) { return waits[static_cast<std::size_t>(waits.size() * q)]; };
        good &= trips > m.trips && part(0.99) < m.wait && ring < 90;
        all.ok &= good;
        FORMAT(b, "\n        10 min, %-11s: %.0f trips; longest standstill %.0f s for half, %.0f s for 95 %%, %.0f s for 99 %%, %.0f s for all; on the ring %.0f s; overlaps=%ld%s",
               *m.name ? m.name : "mostly cars", trips, part(0.5), part(0.95), part(0.99), waits.back(), ring, overlaps, good ? "" : "  <-- FAIL");
        all.detail += b;
    }
    return all;
}

// A turn is for whoever can use it. Given to somebody who stands behind another
// vehicle, taken back and given again, it is lost to everybody else.
Result turns_are_kept() {
    struct Run { const char* name; uint64_t seed; Drive d; int most = 0; };
    const auto run = [](const char* name, uint64_t seed) {
        Run r{name, seed, {}};
        Scenario sc = make_scenario(name, seed);
        World& w = *sc.world;
        w.settings.demand = 1.4;
        struct Turns { int grant = -1; std::vector<int> given; };
        std::map<uint32_t, Turns> turns;
        drive(w, 14400, r.d, [&](int t) {
            for (const Vehicle& v : w.vehicles()) {
                Turns& x = turns[v.id];
                if (x.grant < 0 && v.grant >= 0 && v.v < 0.3) {
                    std::erase_if(x.given, [&](int g) { return g < t - 600; });
                    x.given.push_back(t);
                    r.most = std::max(r.most, static_cast<int>(x.given.size()));
                }
                x.grant = v.grant;
            }
        });
        return r;
    };
    std::vector<std::future<Run>> runs;
    for (const auto& [name, seed] : {std::pair{"boulevard", 1}, std::pair{"boulevard", 2}, std::pair{"rush_hour", 1}})
        runs.push_back(std::async(std::launch::async, run, name, seed));
    Result all;
    all.detail = "most turns given to one standing vehicle within 10 s:";
    for (auto& f : runs) {
        const Run r = f.get();
        all.ok &= clean(r.d) && r.most <= 15;
        char b[120];
        FORMAT(b, " %s %d: %d (overlaps=%ld)", r.name, static_cast<int>(r.seed), r.most, r.d.audit.overlaps);
        all.detail += b;
    }
    return all;
}

// Streets by how many vehicles are on them, busiest first.
std::vector<int> busiest(const World& w) {
    std::map<int, int> load;
    for (const Vehicle& v : w.vehicles()) if (const int s = w.street_of(v.edge); s >= 0) ++load[s];
    std::vector<int> ids;
    for (const auto& [s, k] : load) ids.push_back(s);
    std::stable_sort(ids.begin(), ids.end(), [&](int a, int b) { return load[a] > load[b]; });
    return ids;
}

// Two ribbons on the same asphalt must never carry traffic at the same time.
long head_on(const World& w) {
    std::vector<char> used(w.net.edges.size(), 0);
    for (const Vehicle& v : w.vehicles()) used[v.edge] = 1;
    long n = 0;
    for (const Edge& e : w.net.edges) if (e.reversed && used[e.id] && used[e.rev]) ++n;
    return n;
}

Result osm_road_surgery_safety() {
    return each_preset([](const std::string& id) -> Result {
        // Somebody who cannot leave the roads alone, for 10,000 ticks.
        auto restless = std::async(std::launch::async, [&] {
            Scenario sc = load_preset(id, 3);
            World& w = *sc.world;
            w.settings.demand = 1.4;
            Rng rng(9);
            Drive d;
            long both = 0;
            int done = 0;
            drive(w, 10000, d, [&](int t) {
                both += head_on(w);
                if (t % 180) return;
                const int what = rng.next() % 6;
                if (what == 0) { done += w.undo(); return; }
                if (what == 1 && w.redo()) { ++done; return; }
                if (what <= 3) {
                    const int s = w.street_of(static_cast<int>(rng.uniform() * w.net.edges.size()));
                    if (s < 0) return;
                    RoadState r = w.road_state(s);
                    const int kind = rng.next() % 3;
                    if (kind == 0) r.flow = rng.next() % 4;
                    if (kind == 1) { r.kerb[rng.next() % 2] = rng.next() % 2; r.centre[rng.next() % 2] = rng.next() % 2; }
                    if (kind == 2) r.speed = rng.range(20, 90) / 3.6;
                    done += w.edit_road(s, r).empty();
                } else {
                    const int j = rng.next() % w.net.junctions.size();
                    JunctionState q = w.junction_state(j);
                    const auto& jn = w.net.junctions[j];
                    if (rng.next() % 2) q.lights = !q.lights;
                    else if (rng.next() % 2) q.bans = {jn.connectors[rng.next() % jn.connectors.size()]};
                    else q.yields = {jn.approaches[rng.next() % jn.approaches.size()]};
                    q.greens.clear();
                    done += w.edit_junction(j, q).empty();
                }
            });
            return std::make_tuple(d, both, done);
        });

        Scenario sc = load_preset(id, 7);
        World& w = *sc.world;
        Drive d;
        long both = 0;
        const auto watch = [&](int) { both += head_on(w); };
        drive(w, 5400, d, watch);

        // 1. a busy street becomes one-way, against its present direction if it is one-way already
        int flipped = -1, against = -1;
        for (int s : busiest(w)) {
            if (w.net.edges[s].length() < 50 || w.net.edges[s].length() > 260) continue;
            RoadState r;
            r.flow = w.net.edges[s].twin >= 0 ? RoadState::Along : RoadState::Against;
            if (!w.edit_road(s, r).empty()) continue;
            const int from = r.flow == RoadState::Along ? w.net.edges[s].twin : s;
            against = w.net.edges[from].rev;
            flipped = s;
            break;
        }
        // 2. the kerb lane of another is closed
        int narrowed = -1;
        for (int s : busiest(w)) {
            if (s == flipped) continue;
            RoadState r;
            r.kerb[0] = 1;
            if (w.edit_road(s, r).empty()) { narrowed = s; break; }
        }
        // 3. one junction loses its lights, another gets some
        int dark = -1, lit = -1;
        for (bool ring : {false, true}) for (const Junction& j : w.net.junctions) if (j.signal >= 0 && dark < 0 && j.roundabout == ring) dark = j.id;
        if (dark >= 0) { JunctionState q = w.junction_state(dark); q.lights = false; if (!w.edit_junction(dark, q).empty()) dark = -1; }
        for (const Junction& j : w.net.junctions) {
            if (j.signal >= 0 || j.id == dark || j.approaches.size() < 3 || lit >= 0) continue;
            JunctionState q = w.junction_state(j.id);
            q.lights = true;
            if (w.edit_junction(j.id, q).empty()) lit = j.id;
        }
        const uint64_t before = w.stats().completed;
        long wrong_way = 0, in_closed = 0;
        int opened_after = -1;
        drive(w, 3000, d, [&](int t) {
            watch(t);
            for (const Vehicle& v : w.vehicles()) {
                if (against >= 0 && v.edge == against) { ++wrong_way; if (opened_after < 0) opened_after = t; }
                // Once the cones stand, nobody drives behind them.
                if (narrowed >= 0 && t > 2400 && v.edge == narrowed) {
                    double lo, hi;
                    w.net.edges[narrowed].bounds(v.s, lo, hi);
                    if (v.d + v.half_width() > hi + 0.3 && hi < w.net.edges[narrowed].width / 2 - 2) ++in_closed;
                }
            }
        });
        const uint64_t after = w.stats().completed - before;
        // The street has to run empty before anybody may use its other direction.
        drive(w, 5400, d, [&](int t) {
            watch(t);
            for (const Vehicle& v : w.vehicles()) if (against >= 0 && v.edge == against) { ++wrong_way; if (opened_after < 0) opened_after = 3000 + t; }
        });
        // 4. take it all back
        int undone = 0;
        while (w.undo()) ++undone;
        drive(w, 3000, d, watch);
        for (int more = 0; more < 60 && flipped >= 0 && w.net.edges[flipped].flow != Flow::Open; ++more) drive(w, 120, d, watch);  // the other direction runs empty first
        const bool restored = flipped < 0 || (w.road_state(flipped) == RoadState{} && w.net.edges[flipped].flow == Flow::Open);
        const auto [r, r_both, edits] = restless.get();
        char b[520];
        FORMAT(b, "one-way street %d (reversed half in use after %.0f s, %ld vehicle-ticks), lane closed on %d, junction %d dark, %d lit: %llu trips in the next "
                  "3000 ticks, overlaps=%ld, crashes=%llu, head-on=%ld, behind the cones=%ld, %d edits undone, as before=%s; restless player: %d edits in 10000 ticks, overlaps=%ld, head-on=%ld%s%s",
               flipped, opened_after / 60.0, wrong_way, narrowed, dark, lit, static_cast<unsigned long long>(after), d.audit.overlaps,
               static_cast<unsigned long long>(d.stats.crashes), both, in_closed, undone, restored ? "yes" : "NO", edits, r.audit.overlaps, r_both,
               d.audit.first.empty() && r.audit.first.empty() ? "" : "; first: ", (d.audit.first.empty() ? r.audit.first : d.audit.first).c_str());
        return {clean(d) && clean(r) && d.stats.crashes == 0 && both + r_both == 0 && flipped >= 0 && narrowed >= 0 && dark >= 0 && lit >= 0 && after > 10 && in_closed == 0 &&
                    (against < 0 || wrong_way > 0) && undone == 4 && restored && edits > 10, b};
    });
}

Result osm_magnet_od_routing() {
    return each_preset([](const std::string& id) -> Result {
        // The same four minutes with and without a stadium.
        const auto run = [&](bool with, Drive& d, Magnet& out) {
            Scenario sc = load_preset(id, 13);
            World& w = *sc.world;
            drive(w, 1800, d);
            uint32_t m = 0;
            if (with) {
                // The biggest street that most of the traffic can get to, long enough for a drop-off.
                const auto reach = [&](int e) {
                    double r = 0;
                    w.net.set_targets({e});
                    for (const SpawnZone& z : w.zones()) if (z.entrance && w.net.next_link(z.edge, e) >= 0) r += z.rate;
                    return r;
                };
                std::vector<int> ids;
                for (const Edge& e : w.net.edges) if (!e.connector && !e.ring && e.length() > 60 && e.start_junction >= 0 && e.end_junction >= 0) ids.push_back(e.id);
                std::map<int, double> score;
                for (int e : ids) score[e] = reach(e) * w.net.edges[e].lanes;
                std::stable_sort(ids.begin(), ids.end(), [&](int a, int b2) { return score[a] > score[b2]; });
                for (int e : ids) if (!m) m = w.add_magnet(e, 20, 60, "stadium", "Stadium", 0.4, 4, true);
            }
            const uint64_t before = w.stats().completed;
            drive(w, 14400, d);
            if (m) out = *w.magnet(m);
            return w.stats().completed - before;
        };
        Drive with, without;
        Magnet m, none;
        auto other = std::async(std::launch::async, [&] { return run(false, without, none); });
        const uint64_t a = run(true, with, m), b0 = other.get();
        char b[320];
        FORMAT(b, "stadium on street %d (%zu spaces, lay-by %.1f m): %llu arrivals in 240 s, %llu found it full; trips %llu with it, %llu without; overlaps=%ld, longest jam %.0f s", m.edge,
               m.berths.size(), m.bay, static_cast<unsigned long long>(m.arrivals), static_cast<unsigned long long>(m.turned_away), static_cast<unsigned long long>(a),
               static_cast<unsigned long long>(b0), with.audit.overlaps, with.worst_stuck);
        return {clean(with) && clean(without) && m.arrivals >= 12 && a * 10 >= b0 * 6, b};
    });
}

Result osm_emergency_dispatch() {
    struct Trip { Drive d; int from = -1, to = -1; bool sent = false, arrived = false; int bad_path = 0; double took = 0, metres = 0; std::size_t yielding = 0; std::string why; };
    // One rescue in its own copy of the place: k = 0, 1 from the edge of town to
    // the middle, 2 from the middle out by the nearest exit.
    const auto trip = [](const std::string& id, int k) {
        Trip r;
        Scenario sc = load_preset(id, 17 + k);
        World& w = *sc.world;
        w.settings.demand = 1.2;
        drive(w, 3600, r.d);
        const auto& edges = w.net.edges;
        std::vector<int> outer, inner;
        for (const Edge& e : edges) {
            if (e.connector || e.ring || e.length() < 45) continue;
            (e.start_junction < 0 ? outer : inner).push_back(e.id);
        }
        std::stable_sort(outer.begin(), outer.end(), [&](int a, int b) { return edges[a].rank * edges[a].lanes > edges[b].rank * edges[b].lanes; });
        std::stable_sort(inner.begin(), inner.end(), [&](int a, int b) { return edges[a].spine.eval(20, 0).p.norm() < edges[b].spine.eval(20, 0).p.norm(); });
        int from = -1, to = -1, skip = k == 1;
        for (int f : k < 2 ? outer : inner) {
            for (int x : k < 2 ? inner : std::vector<int>(w.net.sinks())) {
                if (to >= 0 || x == f) continue;
                w.net.set_targets({x});
                if (w.net.next_link(f, x) >= 0) { from = f; to = x; }
            }
            if (to >= 0 && skip-- > 0) to = -1;  // the second trip starts somewhere else
            if (to >= 0) break;
        }
        w.net.set_targets({});
        r.from = from;
        r.to = to;
        const uint32_t car = to < 0 ? 0 : w.dispatch(k == 1 ? VehicleClass::Police : VehicleClass::Emergency, from, 25, 0, to, k < 2 ? 25 : edges[to].length(), &r.why);
        if (!car) return r;
        r.sent = true;
        r.metres = w.missions().back().total;
        const auto look = [&](int) {
            for (const Mission& m : w.missions()) {
                if (m.vehicle != car || r.took > 0) continue;
                if (m.phase != Mission::EnRoute) { r.took = m.elapsed; r.arrived = m.phase != Mission::Lost; continue; }
                const Vehicle* v = w.find(car);
                if (!v) { if (m.distance > 40) ++r.bad_path; continue; }  // left the map this very tick
                // The path has to be connected and end where it was sent.
                for (std::size_t q = 0; q + 1 < m.path.size(); ++q) {
                    const auto& l = edges[m.path[q]].links;
                    if (std::none_of(l.begin(), l.end(), [&](const Link& x) { return x.to == m.path[q + 1]; })) ++r.bad_path;
                }
                if (m.path.empty() || m.path.back() != to) ++r.bad_path;
            }
            std::size_t now = 0;
            for (const Vehicle& v : w.vehicles()) now += v.state == State::EmergencyYield;
            r.yielding = std::max(r.yielding, now);
        };
        for (int t = 0; t < 10800 && r.took <= 0; t += 60) drive(w, 60, r.d, look);
        drive(w, 900, r.d);  // and what it leaves behind
        return r;
    };
    return each_preset([&](const std::string& id) -> Result {
        std::vector<std::future<Trip>> jobs;
        for (int k = 0; k < 3; ++k) jobs.push_back(std::async(std::launch::async, trip, id, k));
        bool ok = true;
        std::size_t yielding = 0;
        std::string text;
        for (int k = 0; k < 3; ++k) {
            const Trip r = jobs[k].get();
            ok = ok && r.sent && r.arrived && clean(r.d) && r.bad_path == 0;
            yielding += r.yielding;
            char b[260];
            FORMAT(b, "%s%s %d->%d: %.0f m in %.0f s, up to %zu make way, broken paths=%d, overlaps=%ld%s%s", k ? "; " : "", k == 0 ? "ambulance in" : k == 1 ? "police in" : "ambulance out", r.from, r.to, r.metres,
                   r.took, r.yielding, r.bad_path, r.d.audit.overlaps, r.arrived ? "" : " NOT ARRIVED ", r.why.c_str());
            text += b;
        }
        return {ok && yielding > 0, text};
    });
}

Result osm_performance_budget() {
    Scenario sc = load_preset("shibuya", 21);
    World& w = *sc.world;
    w.settings.demand = 2.2;
    Rng rng(1);
    const auto top_up = [&](std::size_t to, int tries) {
        for (int k = 0; k < tries && w.vehicles().size() < to; ++k) {
            const Edge& e = w.net.edges[static_cast<std::size_t>(rng.uniform() * w.net.edges.size())];
            if (!e.connector && e.length() > 40) w.drop(static_cast<VehicleClass>(rng.next() % 5), e.id, rng.range(8, e.length() - 12), e.lane_center(static_cast<int>(rng.next() % e.lanes)), 3);
        }
    };
    for (int t = 0; t < 40000 && w.vehicles().size() < 330; ++t) { top_up(330, 4); w.tick(); }
    using clock = std::chrono::steady_clock;
    double total = 0, worst = 0, vehicles = 0;
    std::size_t least = 100000;
    constexpr int n = 3000;
    for (int t = 0; t < n; ++t) {
        const auto a = clock::now();
        w.tick();
        const double ms = std::chrono::duration<double, std::milli>(clock::now() - a).count();
        total += ms;
        worst = std::max(worst, ms);
        vehicles += static_cast<double>(w.vehicles().size());
        least = std::min(least, w.vehicles().size());
        top_up(320, 8);
    }
    char b[240];
    FORMAT(b, "Shibuya, 350 m, %zu ribbons, %.0f vehicles on average (never below %zu): mean tick %.3f ms, worst %.3f ms (budget 4 ms)", w.net.edges.size(), vehicles / n, least, total / n, worst);
    return {least >= 300 && total / n < 4.0, b};
}

}  // namespace

int main(int argc, char** argv) {
    // With arguments, run only the tests whose name contains one of them.
    const auto wanted = [&](const std::string& name) {
        for (int i = 1; i < argc; ++i) if (name.find(argv[i]) != std::string::npos) return true;
        return argc < 2;
    };
    const std::vector<Test> tests = {
        {"test_checker_detects_overlap", checker_detects_overlap},
        {"test_performance_budget", performance_budget},  // first: nothing else is running
        {"test_zero_overlap_all_scenarios", zero_overlap_all_scenarios},
        {"test_numerical_stability", numerical_stability},
        {"test_sublane_multi_vehicle_width", sublane_multi_vehicle_width},
        {"test_obstacle_lateral_avoidance", obstacle_lateral_avoidance},
        {"test_spawn_zone_safety", spawn_zone_safety},
        {"test_intersection_throughput_no_deadlock", intersection_throughput_no_deadlock},
        {"test_emergency_corridor", emergency_corridor},
        {"test_undo_redo", undo_redo},
        {"test_determinism", determinism},
        {"test_osm_performance_budget", osm_performance_budget},
        {"test_osm_import_graph_sanity", osm_import_graph_sanity},
        {"test_osm_zero_overlap_all_presets", osm_zero_overlap_all_presets},
        {"test_roundabout_no_gridlock", roundabout_no_gridlock},
        {"test_side_streets_get_their_turn", side_streets_get_their_turn},
        {"test_turns_are_kept", turns_are_kept},
        {"test_osm_road_surgery_safety", osm_road_surgery_safety},
        {"test_osm_magnet_od_routing", osm_magnet_od_routing},
        {"test_osm_emergency_dispatch", osm_emergency_dispatch},
    };
    int ran = 0, failed = 0;
    const auto t0 = std::chrono::steady_clock::now();
    for (const Test& t : tests) {
        if (!wanted(t.name)) continue;
        ++ran;
        const Result r = t.run();
        if (!r.ok) ++failed;
        std::printf("[%s] %s\n        %s\n", r.ok ? "PASS" : "FAIL", t.name.c_str(), r.detail.c_str());
        std::fflush(stdout);
    }
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("\n%d tests, %d passed, %d failed (%.1f s)\n", ran, ran - failed, failed, secs);
    if (ran == 0) std::printf("no test has a name like that\n");
    return failed || ran == 0 ? 1 : 0;
}
