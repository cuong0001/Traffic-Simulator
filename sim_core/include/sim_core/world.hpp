#pragma once
// The simulated world. One tick is always kDt; nothing here reads a clock.
//
// Tick order:
//   1. signals, crosswalks, sirens          4. perceive and decide (read only)
//   2. spawning                             5. commit motion, one body at a time
//   3. spatial hash, junction bookkeeping   6. departures, watchdogs, statistics
#include <array>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include "sim_core/network.hpp"
#include "sim_core/spatial_hash.hpp"
#include "sim_core/vehicle.hpp"

namespace sim {

using Mix = std::array<double, kClassCount>;  // relative weights

struct Settings {
    double demand = 1.0;          // multiplies every Source
    double aggressiveness = 0.5;  // 0..1
    double discipline = 0.5;      // 0..1, scales how much lane paint matters
    bool rain = false;  // slippery: longer gaps, weaker brakes
    bool incidents = false;       // hard impacts become wrecks
};

enum class ObstacleKind : uint8_t { Cone, Barrier };

struct Obstacle {
    uint32_t id = 0;
    ObstacleKind kind = ObstacleKind::Cone;
    Obb obb;
    double yaw = 0;
    bool user = false;
    int work = -1;  // the street whose closed lane it marks
    // The same body in road coordinates, once for each ribbon it stands on.
    struct OnEdge { int edge; double s, d, hl, hw; };
    std::vector<OnEdge> on;
};

// A rectangle of road that creates vehicles. Network entrances use it too.
// A place that draws part of the traffic: vehicles come, pull in, wait and leave.
struct Magnet {
    uint32_t id = 0;
    int edge = -1;
    double s0 = 0, s1 = 0;
    std::string kind = "mall", label;
    double pull = 0.4;       // share of the light traffic that wants to go here
    double pause = 5;        // s spent at the kerb
    double bay = 0;          // m of lay-by beside the road; 0 where there is no space for one
    std::vector<uint32_t> berths;  // who holds each place, from the upstream end
    uint64_t arrivals = 0, turned_away = 0;
    static constexpr double kSpace = 10;  // m of kerb for each place
    double berth_s(std::size_t k) const { return s0 + 4 + kSpace * k; }
};

// An emergency vehicle on its way.
struct Mission {
    uint32_t vehicle = 0;
    VehicleClass cls = VehicleClass::Emergency;
    int to = -1;
    double s = 0;
    bool leaves = false;     // the destination is an exit
    enum Phase : uint8_t { EnRoute, OnScene, Done, Lost } phase = EnRoute;
    double elapsed = 0, distance = 0, total = 0, rest = 0;  // s, m, m, s left in this phase
    std::vector<int> path;   // edges still to drive
};

// What the player can change about a street. A street is the ribbon a map or
// scenario was built with, and its opposite carriageway if it has one.
struct RoadState {
    enum : int { AsBuilt, Along, Against, Closed };
    int flow = AsBuilt;                  // Along and Against: one way, as seen from the first ribbon
    std::array<int, 2> kerb{}, centre{}; // closed lanes of each ribbon, counted from its right and its left edge
    double speed = 0;                    // m/s; 0 leaves it as built
    bool operator==(const RoadState&) const = default;
};

struct JunctionState {
    bool lights = false;
    double yellow = 3;
    std::vector<double> greens;  // s for each phase; empty: worked out from the lanes
    std::vector<int> yields;     // approaches that give way when there are no lights
    std::vector<int> bans;       // forbidden turns, as connector ids
    bool operator==(const JunctionState&) const = default;
};

// Averages over the last 30 s.
struct Kpi { double speed = 0, throughput = 0, delay = 0, congested = 0, span = 0; };  // km/h, vehicles/min, s, 0..1, s covered

struct SpawnZone {
    uint32_t id = 0;
    int edge = -1;
    double s0 = 0, s1 = 0, d0 = 0, d1 = 0;
    double rate = 20;  // vehicles per minute
    Mix mix{}, home{};  // home: what the map gave an entrance, before a regional mix
    bool active = true;
    bool entrance = false;   // scenario-owned: scaled by demand, may be off the visible road end
    std::vector<int> dests;  // allowed exits; empty means any
    double due = 0;          // fractional vehicles owed
    int burst = 0;
    int pending_class = -1;  // drawn from the mix but waiting for room
    int blocked_ticks = 0;
    std::array<uint32_t, kClassCount> spawned{};
};

struct Stats {
    uint64_t ticks = 0;
    uint64_t spawned = 0, completed = 0;
    uint64_t overlaps = 0;        // pairs found overlapping by the watchdog; must stay 0
    double worst_overlap = 0;     // m
    uint64_t interventions = 0;   // moves refused while losing more than 1 m/s
    uint64_t assists = 0;         // deadlock-breaker activations
    uint64_t crashes = 0;
    uint64_t laps = 0;            // exits missed on a roundabout: round once more
    double mean_speed = 0;        // m/s over moving-capable vehicles
    double throughput = 0;        // completed trips per minute, last 60 s
};

struct OverlapEvent { uint32_t a = 0, b = 0; double depth = 0, time = 0; };

class World {
public:
    explicit World(uint64_t seed = 1) : rng_(seed) {}

    Network net;
    Settings settings;
    bool adaptive = false;  // routes follow the congestion; for maps with a choice of ways

    // Finish construction once `net` is complete.
    void start();
    void tick();

    double time() const { return time_; }
    const Stats& stats() const { return stats_; }
    const std::vector<Vehicle>& vehicles() const { return vehicles_; }
    const std::vector<Obstacle>& obstacles() const { return obstacles_; }
    const std::vector<SpawnZone>& zones() const { return zones_; }
    const OverlapEvent& last_overlap() const { return last_overlap_; }
    const Vehicle* find(uint32_t id) const;

    // ---- user actions. Each returns 0/false when refused and changes nothing.
    uint32_t drop(VehicleClass cls, int edge, double s, double d, double speed = 0, double heading_err = 0);
    bool can_drop(VehicleClass cls, int edge, double s, double d, double heading_err = 0) const;
    uint32_t add_obstacle(ObstacleKind kind, Vec2 p, double yaw, bool user = false);
    bool remove_obstacle(uint32_t id);
    uint32_t add_zone(int edge, double s0, double s1, double d0, double d1, double rate, const Mix& mix, bool user = false);
    SpawnZone* zone(uint32_t id);
    bool remove_zone(uint32_t id);
    void add_entrance(int edge, double rate, const Mix& mix, std::vector<int> dests = {});
    void scale_entrances(double k) { for (SpawnZone& z : zones_) if (z.entrance) z.rate *= k; }
    bool toggle_stall(uint32_t id);
    bool set_stalled(uint32_t id, bool stalled, double tow_after = 0);
    bool boost(uint32_t id);
    bool remove_vehicle(uint32_t id);
    void clear_vehicles();

    // Which vehicles come in at the edges: "" for what the map or scenario has.
    bool set_region(const std::string& name);
    const std::string& region() const { return region_; }

    // ---- road surgery (surgery.cpp). Each returns "" or why it cannot be done.
    int street_of(int edge) const;  // the ribbon that stands for the whole street, or -1
    RoadState road_state(int street) const;
    std::string edit_road(int street, const RoadState& want);
    JunctionState junction_state(int junction) const;
    JunctionState built_junction(int junction) const;  // as it was before anybody changed it
    std::string edit_junction(int junction, const JunctionState& want);
    std::string lane_rule(int edge, int kerb, int centre) const;  // "" when these lanes can be closed
    uint64_t road_version() const { return road_version_; }       // grows whenever the network changes

    // ---- places and errands (errands.cpp)
    uint32_t add_magnet(int edge, double s0, double s1, const std::string& kind, const std::string& label, double pull, double pause, bool user = false);
    Magnet* magnet(uint32_t id);
    bool remove_magnet(uint32_t id);
    const std::vector<Magnet>& magnets() const { return magnets_; }
    // Sends a siren from one point to another. Returns 0 with a reason when it cannot.
    uint32_t dispatch(VehicleClass cls, int from, double s, double d, int to, double to_s, std::string* why = nullptr);
    bool cancel_mission(uint32_t vehicle);
    const std::vector<Mission>& missions() const { return missions_; }

    const Kpi& kpi() const { return kpi_; }

    // Undo history covers everything the player builds or changes on the road.
    bool undo();
    bool redo();
    std::size_t undo_depth() const { return undo_.size(); }
    std::size_t redo_depth() const { return redo_.size(); }
    void forget_edits() { undo_.clear(); redo_.clear(); }  // what is there now is the starting point

    // ---- debug views
    struct CorridorPoint { Vec2 p; double z; };
    std::vector<CorridorPoint> corridor_of(uint32_t id) const;
    std::vector<Vec2> occupied_cells() const { return hash_.occupied_cells(); }

private:
    // --- world.cpp
    void update_environment();
    void update_sirens();
    void update_kpi();
    void run_zone(SpawnZone& z);
    bool try_spawn(SpawnZone& z, VehicleClass cls);
    Vehicle make_vehicle(VehicleClass cls, int edge, double s, double d, double heading_err);
    void choose_link(Vehicle& v);
    int pick_dest(int edge, const std::vector<int>& allowed, bool heavy);
    void finish_tick();
    void watchdogs();
    bool sweeps_past(const Vehicle& v, const Vehicle& w) const;
    bool heads_queue(const Vehicle& v) const;
    bool in_a_circle(const Vehicle& v) const;
    void place(Vehicle& v) const;
    void map_obstacle(Obstacle& o, std::size_t first_edge = 0) const;
    void rebuild_hash();

    // --- surgery.cpp
    std::string change_road(int street, const RoadState& want);
    std::string change_junction(int junction, const JunctionState& want);
    void update_roads();
    void network_changed(std::size_t first_new_edge);
    bool in_use(int edge) const;
    int reverse_of(int edge);
    void lay_out(int street);          // closed lanes, cones and barriers of a street
    void place_works();
    void replan(int junction, const JunctionState* want = nullptr);
    void turn_round(int from, int to, int& edge, double& s0, double& s1, double* d0, double* d1) const;
    std::string no_way_out() const;

    // --- errands.cpp
    void update_errands();
    void update_delays();
    void put_magnet(Magnet m);
    bool drop_magnet(uint32_t id);
    void attract(Vehicle& v);
    void set_targets();
    void fit_bay(Magnet& m) const;
    // Where this vehicle is going to pull in and wait, if anywhere.
    bool berth(const Vehicle& v, BusStop& at, double& gap) const;
    double way_to(const Vehicle& v, int street, double reach) const;
    double lay_by(const Vehicle& v, int edge, double s) const;  // extra width it may use there
    void leave_berth(Vehicle& v);

    // --- the only gate a pose can pass through (motion.cpp)
    struct Hit { int body = -1; SatResult sat; };
    // `from` is the current box: a move that only backs out of a skin is allowed.
    bool pose_is_free(const Obb& o, int self, Hit* hit = nullptr, const Obb* from = nullptr) const;
    const Obb& body_obb(int body) const {
        const int nv = static_cast<int>(vehicles_.size());
        return body < nv ? vehicles_[body].obb : obstacles_[body - nv].obb;
    }

    // --- perception.cpp
    struct Station { Vec2 p, u; double a, z, d, curvature; int edge; double s; };
    struct Path { std::array<Station, 34> st; int n = 0; };
    void build_path(const Vehicle& v, double horizon, Path& out) const;
    double horizon_of(const Vehicle& v) const;
    void perceive(int i);
    double follow_accel(const Vehicle& v, double v0, double gap, double lead_speed, double gap_min) const;
    double comfort_brake(const Vehicle& v) const { return v.spec->b_comfort * (settings.rain ? 0.68 : 1.0); }
    double headway(const Vehicle& v) const;
    double cruise_speed(const Vehicle& v) const;

    // --- lateral.cpp
    struct Neighbour { double a, d, hl, hw, v; int body; bool solid; };
    void gather_neighbours(int i, double back, double ahead, std::vector<Neighbour>& out) const;
    void plan_lateral(int i);

    // --- junctions.cpp
    struct Occupant { int veh; double s; };  // centre position in the connector's coordinates
    void update_junctions();
    int hooked_by(int i, int cid, double dist) const;
    bool stays_outside(const Vehicle& v, const Edge& c, const Vehicle& w, const Edge& o) const;
    void request_grants();
    std::vector<int> reserved_;  // paths kept for a starved vehicle this tick
    bool may_enter(int i, int connector, double dist);
    bool brief(const Edge& street) const;
    double arrives(const Vehicle& v, const Edge& c) const;
    double needs(const Vehicle& v) const;
    double room_in(int i, const Edge& c, uint32_t* whom = nullptr) const;
    struct Place { int street; double d, half; };
    std::vector<Place> promised_;  // the next room in these strips is for somebody who has waited for long
    double junction_stop_gap(const Vehicle& v, bool& stop, ThreatKind& kind);
    double box_yield_gap(int i, uint32_t* whom = nullptr) const;
    double connector_speed(const Vehicle& v, const Edge& c) const;

    // --- circles.cpp
    std::vector<double> taken_;  // per roundabout: m2 in use or promised
    std::vector<char> kept_;     // per roundabout: the next places are for somebody who has waited for long
    void update_circles();
    bool ring_full(int circle) const;
    bool entering(const Edge& c) const;
    bool room_beyond(int i, const Edge& c) const;
    bool joins_queue(const Edge& c) const;
    void other_way_out(Vehicle& v, int from, int jammed);
    void sort_out(Vehicle& leaving, Vehicle& staying, bool ahead) const;
    bool exit_crossed(int i, const Edge& c, double dist) const;
    void go_round(int i);
    bool may_join(int i, int connector, double dist);
    uint32_t gap_blocked_by(int i, const Edge& c, const Conflict& k, double front) const;
    double ring_hold(int i, int connector, double front, uint32_t* whom = nullptr) const;

    // --- motion.cpp
    void commit(int i);
    void settle(Vehicle& v, Vec2 centre, double yaw) const;
    Vec2 point_ahead(const Vehicle& v, double s, double d) const;
    void crash(int i, int other);

    struct Edit {
        enum Kind : uint8_t { OnObstacle, OnZone, OnMagnet, OnRoad, OnJunction } kind = OnObstacle;
        bool added = true;
        Obstacle obstacle{};
        SpawnZone zone{};
        Magnet magnet{};
        int id = -1;  // street or junction
        RoadState road[2]{};          // before and after
        JunctionState junction[2]{};
    };
    bool apply_edit(const Edit& e, bool forward);
    void record(Edit e);
    void record(bool added, const Obstacle& o) { Edit e; e.kind = Edit::OnObstacle; e.added = added; e.obstacle = o; record(std::move(e)); }
    void record(bool added, const SpawnZone& z) { Edit e; e.kind = Edit::OnZone; e.added = added; e.zone = z; record(std::move(e)); }
    void record(bool added, const Magnet& m) { Edit e; e.kind = Edit::OnMagnet; e.added = added; e.magnet = m; record(std::move(e)); }

    std::vector<Vehicle> vehicles_;
    std::vector<Obstacle> obstacles_;
    std::vector<SpawnZone> zones_;
    std::vector<Edit> undo_, redo_;
    std::vector<Magnet> magnets_;
    std::vector<Mission> missions_;

    std::map<int, RoadState> roads_;          // streets that differ from what was built
    std::map<int, JunctionState> built_junctions_;  // of those that were changed
    std::map<int, double> built_speed_;       // per ribbon, once it has been changed
    std::vector<int> changing_;               // ribbons that are running empty or waiting to open
    struct Work { int street, edge; ObstacleKind kind; double s, d; };
    std::vector<Work> works_;                 // cones that still wait for a free spot
    uint64_t road_version_ = 0;
    std::string region_;

    Kpi kpi_;
    struct Sample { double speed, lost, slow; };
    std::deque<Sample> samples_;

    mutable SpatialHash hash_;
    std::vector<Aabb> boxes_;
    std::vector<std::vector<int>> on_edge_;         // vehicle indices per edge
    std::vector<std::vector<Occupant>> occupants_;  // per connector
    std::vector<std::vector<int>> approaching_;     // per connector, not yet granted
    // Working buffers kept between ticks. Members, not thread_local: MinGW's
    // static runtime frees thread_local storage before running its destructors.
    struct Request { int i, turn; double dist; };
    std::vector<Request> requests_;
    std::vector<Neighbour> scratch_;

    Rng rng_;
    double time_ = 0;
    uint32_t next_id_ = 1;
    uint64_t next_grant_ = 1;
    Stats stats_;
    OverlapEvent last_overlap_;
    std::deque<double> completions_;
};

}  // namespace sim
