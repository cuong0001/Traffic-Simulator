#pragma once
#include <array>
#include <cstdint>

#include "sim_core/math.hpp"
#include "sim_core/network.hpp"

namespace sim {

enum class VehicleClass : uint8_t { Motorbike, Car, Van, Bus, Truck, Emergency, Police };
constexpr int kClassCount = 7;

struct ClassSpec {
    const char* name;
    double length, width, height;      // m
    double v_max;                      // m/s
    double a_max, b_comfort, b_max;    // m/s^2
    double turn_radius, wheelbase;     // m
    double lane_discipline;            // 0 ignores markings, 1 hugs the centre
    double lateral_speed;              // m/s sideways when manoeuvring
    double gap_long, gap_lat;          // m kept to others at a standstill
    double headway;                    // s
    double patience;                   // s of waiting before accepting tighter gaps
    double corner_accel;               // m/s^2 tolerated in bends
};

inline const ClassSpec& spec_of(VehicleClass c) {
    static const std::array<ClassSpec, kClassCount> table{{
        //            L     W     H     vmax  a    b    bmax  Rmin  wb   disc  vlat gapL gapW  T    pat  alat
        {"Motorbike", 2.0,  0.75, 1.35, 22.0, 3.2, 3.2, 7.5,  2.2,  1.35, 0.06, 1.7, 0.6, 0.18, 0.7, 7,   3.4},
        {"Car",       4.4,  1.8,  1.45, 33.0, 2.6, 2.8, 8.0,  5.0,  2.65, 0.85, 1.2, 1.3, 0.28, 1.1, 14,  2.8},
        {"Van",       5.0,  2.0,  1.95, 28.0, 2.1, 2.6, 7.5,  5.6,  3.0,  0.90, 1.1, 1.5, 0.30, 1.2, 15,  2.4},
        {"Bus",       11.0, 2.5,  3.1,  22.0, 1.2, 1.9, 6.0,  7.6,  5.8,  0.95, 0.9, 1.8, 0.32, 1.4, 20,  1.7},
        {"Truck",     9.0,  2.5,  3.4,  24.0, 1.1, 1.8, 5.5,  7.4,  5.2,  1.00, 0.8, 2.0, 0.34, 1.6, 22,  1.7},
        {"Emergency", 5.6,  2.05, 2.6,  34.0, 2.9, 3.2, 8.0,  5.6,  3.3,  0.10, 1.5, 1.1, 0.20, 0.8, 3,   3.0},
        {"Police",    4.6,  1.85, 1.6,  38.0, 3.6, 3.6, 8.5,  5.0,  2.75, 0.10, 1.6, 1.1, 0.20, 0.7, 3,   3.4},
    }};
    return table[static_cast<std::size_t>(c)];
}

enum class State : uint8_t {
    Cruising, Following, Filtering, Overtaking, Braking, WaitingSignal, Yielding,
    EmergencyYield, BusStop, Stalled, Crashed, Stuck
};

enum class ThreatKind : uint8_t { None, Vehicle, Obstacle, Signal, Yield, Crosswalk, BusStop, RoadEdge, Merge };

// What a vehicle is braking for.
struct Threat {
    ThreatKind kind = ThreatKind::None;
    double gap = 1e9;     // bumper to contact, along the path
    double speed = 0;     // of the threat, along the path
    uint32_t id = 0;      // vehicle or obstacle id
    int body = -1;        // index this tick only
    Vec2 point;           // where the contact would be
    double ttc = 1e9;
};

constexpr int kGiveUpLane = 150;  // ticks at the line in the wrong lane before taking what is there

struct Vehicle {
    uint32_t id = 0;
    VehicleClass cls = VehicleClass::Car;
    const ClassSpec* spec = nullptr;

    // Temperament, fixed at birth
    double speed_factor = 1.0, boldness = 0.5;
    float paint = 0;

    // Motion state
    int edge = -1;
    double s = 0, d = 0;
    double heading_err = 0;  // to the right of the road direction
    double v = 0, a = 0, steer = 0, v_lat = 0, yaw_rate = 0;
    Pose pose;
    Obb obb;

    // Intent
    int dest = -1, link = -1;
    double d_target = 0;
    int blinker = 0;            // -1 left, +1 right
    int merge_want = 0;         // like blinker, but must get over
    double merge_d = 0;         // where it wants to be
    int siren_side = 0;         // -1 / +1 while clearing a corridor
    bool siren_ignored = false; // blocked ahead: getting out of the way means going on
    double siren_gap = 1e9;     // distance back to the siren
    double match_speed = 1e9;   // cap used to fall back behind a blocking neighbour
    int bus_stop = -1;
    double dwell = 0;
    uint32_t magnet = 0;        // the place it is visiting
    int berth = -1;             // its space there
    int after = -1;             // where it goes afterwards
    int scene = -1;             // a siren's destination street, and how far along
    double scene_s = 0;
    double lost = 0;            // s it has lost to other traffic so far

    // Perception result
    Threat threat;
    double accel_cmd = 0;
    bool lawful_wait = false;   // stationary for a good reason, directly or through the queue
    int lawful_hops = 0;        // how many vehicles ahead that reason is
    bool boxed_in = false;      // no way round a blockage exists

    // Junction
    int grant = -1;             // connector id
    uint64_t grant_seq = 0;
    bool exit_blocked = false;
    uint32_t waiting_for = 0;   // the vehicle that kept us from getting a grant
    uint32_t behind = 0;        // stands in front of us, past the line, and has not been let in either
    double ask_again = 0;       // time until which we leave the asking to them
    double wait = 0;
    double at_edge = 0;         // s spent past the line, waiting for a gap in the ring
    double stood = 0;           // s spent standing in queues, at the front of them or further back
    int missed = 0;             // times it could not get out of the roundabout it is on
    double lingered = 0;        // s it has held back at the way out to let somebody pass
    bool lets_pass = false;     // and does so now

    // Condition
    bool stalled = false, crashed = false, siren = false, alert = false;
    int wedge_count = 0;
    uint32_t touching = 0;           // last body that refused us a move
    double wedged = 0, reverse = 0;  // s pressed against something; s left of backing off
    double after_you = 0;       // s left, once backed off, of letting `touching` go first
    bool in_the_way = false;  // holds up somebody who already has the right of way
    Vec2 stuck_at;            // where the current stop began
    double courtesy = 0;  // s spent holding a gap open; negative while taking a rest from it
    double tow_timer = 0, stuck_time = 0, assist = 0, boost = 0, age = 0;
    int misaligned_ticks = 0;
    State state = State::Cruising;

    // Secondary motion for the renderer
    double body_pitch = 0, body_roll = 0;

    double half_length() const { return spec->length / 2; }
    double half_width() const { return spec->width / 2; }
    // Extents along and across the road, allowing for heading.
    double road_hl() const { return half_length() * std::abs(std::cos(heading_err)) + half_width() * std::abs(std::sin(heading_err)); }
    double road_hw() const { return half_length() * std::abs(std::sin(heading_err)) + half_width() * std::abs(std::cos(heading_err)); }
    bool heavy() const { return spec->length > 7; }
    bool rescue() const { return cls == VehicleClass::Emergency || cls == VehicleClass::Police; }
    bool immobile() const { return stalled || crashed; }
};

}  // namespace sim
