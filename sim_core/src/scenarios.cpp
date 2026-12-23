#include "sim_core/scenarios.hpp"

#include <stdexcept>

namespace sim {

namespace {

//                    bike  car   van   bus   truck emergency
constexpr Mix kBalanced{0.30, 0.45, 0.13, 0.05, 0.07, 0.0};
constexpr Mix kRush{0.34, 0.46, 0.12, 0.04, 0.04, 0.0};
constexpr Mix kAsian{0.55, 0.28, 0.08, 0.08, 0.01, 0.0};
constexpr Mix kHighway{0.10, 0.52, 0.16, 0.05, 0.17, 0.0};
constexpr Mix kSiren{0, 0, 0, 0, 0, 1};

struct StreetSpec { int lanes; double lane_w, median, speed; };
struct Arm { int in, out; };  // towards and away from the junction

double half_width(const StreetSpec& s) { return s.median / 2 + s.lanes * s.lane_w; }

// Two one-way carriageways between a and b, driving on the right.
// Returns {a to b, b to a}.
std::pair<int, int> street(Network& n, Vec2 a, Vec2 b, const StreetSpec& s) {
    const Vec2 r = (b - a).unit().right() * (s.median / 2 + s.lanes * s.lane_w / 2);
    const int ab = n.add_line(a + r, b + r, s.lanes, s.lane_w, s.speed);
    const int ba = n.add_line(b - r, a - r, s.lanes, s.lane_w, s.speed);
    n.edges[ab].twin = ba;
    n.edges[ba].twin = ab;
    return {ab, ba};
}

double end_yaw(const Network& n, int e) { return n.edges[e].spine.eval(n.edges[e].length(), 0).yaw; }
double start_yaw(const Network& n, int e) { return n.edges[e].spine.eval(0, 0).yaw; }

struct Priorities { int through, right, left; };

// All turns at a crossing. Arms are listed counter-clockwise. Signal groups are
// 2k for straight and right from arm k, 2k+1 for left.
void wire(Network& n, int j, const std::vector<Arm>& arms, const std::vector<Priorities>& prio) {
    for (std::size_t k = 0; k < arms.size(); ++k) {
        const int in = arms[k].in;
        const int lanes = n.edges[in].lanes;
        for (std::size_t m = 0; m < arms.size(); ++m) {
            if (m == k) continue;
            const int out = arms[m].out;
            const int out_lanes = n.edges[out].lanes;
            const double turn = wrap_angle(start_yaw(n, out) - end_yaw(n, in));
            const int g = static_cast<int>(2 * k);
            if (turn > 0.6) {
                n.connect(j, in, 0, 0, out, 0, Turn::Left, prio[k].left, g + 1);
            } else if (turn < -0.6) {
                n.connect(j, in, lanes - 1, lanes - 1, out, out_lanes - 1, Turn::Right, prio[k].right, g);
            } else {
                const int first = lanes >= 3 ? 1 : 0;  // wide approaches keep a turning lane
                const int count = std::min(lanes - first, out_lanes);
                const int l0 = lanes - count;
                n.connect(j, in, l0, lanes - 1, out, out_lanes - count, Turn::Straight, prio[k].through, g);
            }
        }
    }
}

void set_stop_lines(Network& n, int edge, bool waiting_box) {
    Edge& e = n.edges[edge];
    e.waiting_box = waiting_box;
    e.stop_line = e.length() - (waiting_box ? 5.2 : 1.0);
    e.stop_line_bike = e.length() - 0.5;
}

// Two-street signal: each street gets a main phase, then a left-turn phase.
void add_signal(Network& n, int j, double main_a, double left_a, double main_b, double left_b, double offset) {
    Signal s;
    s.id = static_cast<int>(n.signals.size());
    s.junction = j;
    s.groups = 8;
    s.phases = {{{0, 1, 4, 5}, main_a}, {{1, 5}, left_a}, {{2, 3, 6, 7}, main_b}, {{3, 7}, left_b}};
    s.t = offset;
    while (s.t >= s.phase_length(s.phase)) {
        s.t -= s.phase_length(s.phase);
        s.phase = (s.phase + 1) % static_cast<int>(s.phases.size());
    }
    n.signals.push_back(s);
    n.junctions[j].signal = s.id;
}

// A lone signalised crossing. Arms: east, north, west, south.
std::vector<Arm> crossing(Network& n, const StreetSpec& ew, const StreetSpec& ns, double reach_ew, double reach_ns, bool box) {
    constexpr double corner = 8.0;
    const double bx = half_width(ns) + corner, by = half_width(ew) + corner;
    const int j = n.add_junction({0, 0}, std::max(bx, by));
    const auto arm = [&](Vec2 dir, double inner, double reach, const StreetSpec& s) {
        const auto [out, in] = street(n, dir * inner, dir * reach, s);
        set_stop_lines(n, in, box);
        return Arm{in, out};
    };
    const std::vector<Arm> arms = {arm({1, 0}, bx, reach_ew, ew), arm({0, 1}, by, reach_ns, ns),
                                   arm({-1, 0}, bx, reach_ew, ew), arm({0, -1}, by, reach_ns, ns)};
    wire(n, j, arms, std::vector<Priorities>(4, {3, 2, 1}));
    return arms;
}

// ------------------------------------------------------------- scenarios ----

// Part of the scenario: if it does not fit, the scenario itself is wrong.
void place(World& w, ObstacleKind kind, const Pose& p) {
    if (!w.add_obstacle(kind, p.p, p.yaw)) throw std::logic_error("a scenario obstacle does not fit");
}

void rush_hour(Scenario& sc) {
    World& w = *sc.world;
    const StreetSpec s{3, 3.5, 1.6, 14.0};
    const auto arms = crossing(w.net, s, s, 190, 190, true);
    add_signal(w.net, 0, 17, 8, 17, 8, 0);
    w.start();
    for (const Arm& a : arms) w.add_entrance(a.in, 24, kRush);
}

void highway(Scenario& sc) {
    World& w = *sc.world;
    const double lane = 3.6, off = 2.0 + 1.5 * lane, len = 640;
    const int east = w.net.add_line({-len / 2, -off}, {len / 2, -off}, 3, lane, 25.0);
    const int west = w.net.add_line({len / 2, off}, {-len / 2, off}, 3, lane, 25.0);
    // A gentle rise before the works.
    const auto rise = [](double x) {
        const double t = std::clamp((x + 300) / 220, 0.0, 1.0);
        const double q = std::sin(kPi * t);
        return 4.5 * q * q;
    };
    for (int e : {east, west}) {
        auto& sp = w.net.edges[e].spine;
        const double x0 = sp.samples().front().p.x, sgn = e == east ? 1 : -1;
        sp.set_height([&](double s) { return rise(x0 + sgn * s); });
    }
    Edge& e = w.net.edges[east];
    const double h = e.width / 2, t0 = 270, t1 = 350, t2 = 470, t3 = 495;
    e.limits = {{0, -h, h}, {t0, -h, h}, {t1, -h, h - lane}, {t2, -h, h - lane}, {t3, -h, h}};
    w.start();
    const auto hi_at = [&](double s) { double lo, hi; w.net.edges[east].bounds(s, lo, hi); return hi; };
    const auto put = [&](ObstacleKind k, double s, double d) {
        const Pose p = w.net.edges[east].spine.eval(s, d);
        place(w, k, p);
    };
    for (double s = t0 + 8; s < t1; s += 6) put(ObstacleKind::Cone, s, std::min(h - 0.3, hi_at(s) + 0.35));
    for (double s = t1; s <= t2; s += 9) put(ObstacleKind::Cone, s, hi_at(s) + 0.35);
    for (double s = t1 + 4; s <= t2; s += 24) put(ObstacleKind::Barrier, s, h - 1.3);
    w.add_entrance(east, 58, kHighway);
    w.add_entrance(west, 40, kHighway);
    for (double s : {110.0, 200.0}) {
        const Pose p = w.net.edges[east].spine.eval(s, h + 2.2);
        sc.props.push_back({"works_sign", p.p.x, p.p.y, p.z, p.yaw, t0 - s});
    }
    const Pose a = w.net.edges[east].spine.eval(t1 - 6, h - 1.4);
    sc.props.push_back({"arrow_board", a.p.x, a.p.y, a.z, a.yaw, 1});
}

void roundabout(Scenario& sc) {
    World& w = *sc.world;
    Network& n = w.net;
    constexpr double R = 30, lane = 4.0;
    const StreetSpec s{2, 3.5, 3.0, 13.0};
    const double half = 0.40;             // junction arc either side of each arm, radians
    std::vector<int> weave(4), outs(4), ins(4);
    for (int k = 0; k < 4; ++k)
        n.edges[weave[k] = n.add_arc({0, 0}, R, k * kPi / 2 + half, (k + 1) * kPi / 2 - half, 2, lane, 8.5)].ring = true;
    for (int k = 0; k < 4; ++k) {
        const Vec2 dir = heading(k * kPi / 2);
        const auto [out, in] = street(n, dir * (R + 21), dir * 200, s);
        outs[k] = out;
        ins[k] = in;
        const int j = n.add_junction(dir * R, 20);
        n.junctions[j].roundabout = true;
        const int before = weave[(k + 3) % 4], after = weave[k];
        n.connect(j, before, 0, 1, after, 0, Turn::Straight, 5, -1);  // staying on the ring
        n.connect(j, before, 1, 1, out, 1, Turn::Exit, 5, -1);
        n.connect(j, in, 0, 1, after, 0, Turn::Merge, 1, -1);
        set_stop_lines(n, in, false);
    }
    w.start();
    // Right, straight on (twice as many) and left. Hardly anybody drives all the
    // way round to go back where they came from.
    for (int k = 0; k < 4; ++k)
        w.add_entrance(ins[k], 11, kBalanced, {outs[(k + 1) % 4], outs[(k + 2) % 4], outs[(k + 2) % 4], outs[(k + 3) % 4]});
    sc.props.push_back({"plaza", 0, 0, 0, 0, R - lane - 1.2});
}

void boulevard(Scenario& sc) {
    World& w = *sc.world;
    Network& n = w.net;
    const StreetSpec ew{4, 3.4, 2.4, 13.5}, ns{2, 3.4, 0.6, 11.0};
    const auto arms = crossing(n, ew, ns, 250, 130, true);
    add_signal(n, 0, 24, 7, 12, 5, 0);
    const auto stop = [&](int edge, double b0) {
        n.bus_stops.push_back({static_cast<int>(n.bus_stops.size()), edge, b0 + 33, b0, b0 + 56, 3.0, 8.0});
    };
    stop(arms[0].in, 70); stop(arms[2].in, 70);
    stop(arms[0].out, 55); stop(arms[2].out, 55);
    w.start();
    w.add_entrance(arms[0].in, 40, kAsian);
    w.add_entrance(arms[2].in, 40, kAsian);
    w.add_entrance(arms[1].in, 9, kAsian);
    w.add_entrance(arms[3].in, 9, kAsian);
}

void emergency(Scenario& sc) {
    World& w = *sc.world;
    const StreetSpec ew{3, 3.5, 1.6, 14.0}, ns{2, 3.5, 0.6, 12.0};
    const auto arms = crossing(w.net, ew, ns, 260, 130, true);
    add_signal(w.net, 0, 22, 7, 13, 6, 0);
    w.start();
    const int hit = arms[2].in;  // eastbound
    const uint32_t id = w.drop(VehicleClass::Truck, hit, 125, 2.35, 0, 0.3);
    w.set_stalled(id, true);
    for (double back : {14.0, 19.0, 24.0}) {
        const Pose p = w.net.edges[hit].spine.eval(125 - back, 3.6 - (24 - back) * 0.12);
        place(w, ObstacleKind::Cone, p);
    }
    w.add_entrance(arms[0].in, 22, kRush);
    w.add_entrance(arms[2].in, 20, kRush);
    w.add_entrance(arms[1].in, 9, kRush);
    w.add_entrance(arms[3].in, 9, kRush);
    w.add_entrance(arms[2].in, 1.6, kSiren, {arms[0].out});
    w.add_entrance(arms[0].in, 1.0, kSiren, {arms[2].out});
}

void t_junction(Scenario& sc) {
    World& w = *sc.world;
    Network& n = w.net;
    const StreetSpec main{2, 3.5, 0.8, 13.0}, side{1, 4.5, 1.6, 10.0};
    const double bx = half_width(side) + 10, by = half_width(main) + 10;
    const int j = n.add_junction({0, 0}, 18);
    const auto e = street(n, {bx, 0}, {210, 0}, main);
    const auto wst = street(n, {-bx, 0}, {-210, 0}, main);
    const auto so = street(n, {0, -by}, {0, -130}, side);
    const std::vector<Arm> arms = {{e.second, e.first}, {wst.second, wst.first}, {so.second, so.first}};
    wire(n, j, arms, {{5, 4, 3}, {5, 4, 3}, {2, 2, 1}});
    set_stop_lines(n, so.second, false);
    n.edges[so.second].stop_line -= 3.0;       // clear of trucks turning in
    n.edges[so.second].stop_line_bike -= 2.0;
    // Zebra across the main road, well west of the junction.
    Crosswalk c;
    c.id = 0;
    const double x = -95, half = half_width(main);
    c.a = {x, -half - 1.5};
    c.b = {x, half + 1.5};
    c.period = 34; c.walk = 10;
    const auto before = [&](int edge) { return n.edges[edge].spine.project({x, 0}).x - c.width / 2 - 1.2; };
    c.stops = {{wst.second, before(wst.second)}, {wst.first, before(wst.first)}};
    n.crosswalks.push_back(c);
    w.start();
    w.add_entrance(e.second, 19, kBalanced);
    w.add_entrance(wst.second, 19, kBalanced);
    w.add_entrance(so.second, 8, kBalanced);
}

void sandbox(Scenario& sc) {
    World& w = *sc.world;
    Network& n = w.net;
    const StreetSpec s{2, 3.5, 0.8, 13.0};
    constexpr int N = 3;
    constexpr double pitch = 135, tail = 105;
    const double box = half_width(s) + 8;
    const auto at = [&](int c, int r) { return Vec2{(c - 1) * pitch, (r - 1) * pitch}; };
    std::vector<std::vector<Arm>> arms(N * N, std::vector<Arm>(4, Arm{-1, -1}));  // E N W S
    for (int r = 0; r < N; ++r) for (int c = 0; c < N; ++c) n.add_junction(at(c, r), box);
    std::vector<int> entrances;
    const Vec2 dirs[4] = {{1, 0}, {0, 1}, {-1, 0}, {0, -1}};
    for (int r = 0; r < N; ++r) for (int c = 0; c < N; ++c) for (int k = 0; k < 4; ++k) {
        const int c2 = c + static_cast<int>(dirs[k].x), r2 = r + static_cast<int>(dirs[k].y);
        const Vec2 a = at(c, r) + dirs[k] * box;
        if (c2 >= 0 && c2 < N && r2 >= 0 && r2 < N) {
            if (k >= 2) continue;  // built from the other side
            const auto [out, in] = street(n, a, at(c2, r2) - dirs[k] * box, s);
            arms[r * N + c][k] = {in, out};
            arms[r2 * N + c2][k + 2] = {out, in};
        } else {
            const auto [out, in] = street(n, a, a + dirs[k] * tail, s);
            arms[r * N + c][k] = {in, out};
            entrances.push_back(in);
        }
    }
    for (int j = 0; j < N * N; ++j) {
        wire(n, j, arms[j], std::vector<Priorities>(4, {3, 2, 1}));
        for (const Arm& a : arms[j]) set_stop_lines(n, a.in, true);
        add_signal(n, j, 15, 6, 15, 6, (j * 11) % 40);
    }
    w.start();
    for (int e : entrances) w.add_entrance(e, 3.5, kBalanced);
}

struct Entry { ScenarioInfo info; void (*build)(Scenario&); };

const std::vector<Entry>& entries() {
    static const std::vector<Entry> list = {
        {{"rush_hour", "Rush Hour Intersection",
          "Three lanes a side, protected lefts, and a waiting box where scooters gather on red.",
          {95, -105, 85, 0, 0, 0}, {24, -44, 2.2, 0, 8, 1.5}, {40, -46, 24, -2, 2, 0}}, rush_hour},
        {{"highway", "Highway Zipper Merge",
          "Three lanes squeeze into two at the works. Watch the shockwave travel backwards.",
          {-40, -120, 80, 30, 0, 0}, {-20, -16.6, 3.0, 45, -7, 1.0}, {75, -42, 20, 5, -6, 0}}, highway},
        {{"roundabout", "Urban Roundabout",
          "Two lanes circulate round the monument. Entries give way to the ring.",
          {80, -90, 80, 0, 0, 0}, {44, -30, 2.4, 10, 12, 2}, {52, -52, 30, 0, 4, 0}}, roundabout},
        {{"boulevard", "Metropolis Boulevard",
          "More than half the traffic is motorbikes, filtering past cars and buses at their stops.",
          {120, -110, 80, 0, 0, 0}, {-70, -17, 2.2, -20, -6, 1.4}, {-62, -40, 17, -22, -4, 0}}, boulevard},
        {{"emergency", "Emergency Corridor",
          "A broken-down truck blocks a lane and a half. Ambulances part the queue.",
          {-60, -120, 85, -60, 0, 0}, {-168, -16, 2.4, -130, -5, 1.4}, {-92, 5, 11, -138, -6, 0}}, emergency},
        {{"t_junction", "T-Junction and Crosswalk",
          "No signals: the side road waits for gaps while a zebra sends stop-and-go waves.",
          {70, -110, 75, -25, 0, 0}, {-86, -11, 2.0, -103, 1, 1.2}, {30, -48, 22, -20, 0, 0}}, t_junction},
        {{"sandbox", "Open Sandbox",
          "Nine signalled junctions and light traffic. Paint spawn zones and drop obstacles.",
          {210, -260, 190, 0, 0, 0}, {12, -40, 2.2, 0, 10, 2}, {70, -90, 60, 0, 0, 0}}, sandbox},
    };
    return list;
}

}  // namespace

const std::vector<ScenarioInfo>& scenario_list() {
    static const std::vector<ScenarioInfo> list = [] {
        std::vector<ScenarioInfo> l;
        for (const Entry& e : entries()) l.push_back(e.info);
        return l;
    }();
    return list;
}

Scenario make_scenario(const std::string& id, uint64_t seed) {
    for (const Entry& e : entries()) {
        if (e.info.id != id) continue;
        Scenario sc;
        sc.info = e.info;
        sc.world = std::make_unique<World>(seed);
        e.build(sc);
        return sc;
    }
    throw std::invalid_argument("unknown scenario: " + id);
}

Mix mix_preset(const std::string& name) {
    if (name == "rush") return {0.10, 0.65, 0.20, 0.03, 0.02, 0};
    if (name == "motorbikes") return {0.92, 0.08, 0, 0, 0, 0};
    if (name == "freight") return {0, 0.10, 0.25, 0.10, 0.55, 0};
    if (name == "emergency") return {0.10, 0.35, 0.05, 0, 0, 0.50};
    return kBalanced;
}

}  // namespace sim
