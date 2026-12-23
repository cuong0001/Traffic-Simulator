// Kinematic bicycle on a road ribbon, and the gate that makes overlap impossible.
//
// Proof of the invariant "no two bodies overlap": it holds when the world is
// empty; every way of adding a body refuses an occupied spot; and commit() only
// ever replaces a pose by one that is clear of every other body's *current*
// pose. Standing still is always available, so there is always a legal move.
#include "sim_core/world.hpp"

namespace sim {

namespace {
constexpr double kSkin = 0.02;       // m of air kept around a moving body
constexpr double kHardSkin = 0.002;  // m that is never given up, whatever the reason

double approach(double v, double target, double step) { return v + std::clamp(target - v, -step, step); }
}  // namespace

void World::place(Vehicle& v) const {
    v.pose = net.edges[v.edge].spine.eval(v.s, v.d);
    v.pose.yaw = wrap_angle(v.pose.yaw - v.heading_err);
    v.obb = {v.pose.p, heading(v.pose.yaw), v.half_length(), v.half_width(), v.pose.z};
}

// World position is the truth; (s, d) is found from it by projection, starting
// from the old s. Two Newton steps are exact to well under a millimetre here.
void World::settle(Vehicle& v, Vec2 centre, double yaw) const {
    for (int hop = 0; hop < 2; ++hop) {
        const Edge& e = net.edges[v.edge];
        for (int k = 0; k < 2; ++k) {
            const Frame q = e.spine.frame(v.s, 0);
            v.d = (centre - q.p).dot(q.u.right());
            v.s += (centre - q.p).dot(q.u) / std::max(0.25, 1.0 + q.curvature * v.d);
        }
        if (v.s <= e.length() || v.link < 0 || v.link >= static_cast<int>(e.links.size()) || hop) break;
        v.s -= e.length();
        v.edge = e.links[v.link].to;
    }
    const Pose q = net.edges[v.edge].spine.eval(v.s, 0);
    v.d = (centre - q.p).dot(heading(q.yaw).right());
    v.pose = {centre, q.z, wrap_angle(yaw), q.pitch};
    v.heading_err = wrap_angle(q.yaw - yaw);
    v.obb = {centre, heading(yaw), v.half_length(), v.half_width(), q.z};
}

// A point on the intended line, following the route onto the next ribbon.
Vec2 World::point_ahead(const Vehicle& v, double s, double d) const {
    const Edge& e = net.edges[v.edge];
    if (s > e.length() && v.link >= 0 && v.link < static_cast<int>(e.links.size())) {
        const Link& l = e.links[v.link];
        const Edge& n = net.edges[l.to];
        const double room = std::max(0.0, n.width / 2 - v.half_width() - 0.1);
        return n.spine.frame(s - e.length(), std::clamp(d - l.offset, -room, room)).p;
    }
    return e.spine.frame(s, d).p;
}

bool World::pose_is_free(const Obb& o, int self, Hit* hit, const Obb* from) const {
    const Obb mine = o.inflated(kSkin);
    Aabb area = Aabb::of(mine);
    // The hash was built at the start of the tick; bodies have moved since.
    area.x0 -= 1; area.y0 -= 1; area.x1 += 1; area.y1 += 1;
    const double r = mine.radius();
    bool free = true;
    hash_.query(area, [&](uint32_t j) {
        if (static_cast<int>(j) == self) return;
        const Obb& other = body_obb(static_cast<int>(j));
        const Vec2 d = other.c - mine.c;
        const double rr = r + other.radius();
        if (d.dot(d) > rr * rr) return;
        const SatResult sat = obb_sat(mine, other);
        if (!sat.overlap) return;
        // Already inside the other's skin (it turned, say): moving apart must
        // stay possible, or the two are glued together. The boxes themselves
        // still have to be clear.
        if (from && !obb_sat(o.inflated(kHardSkin), other).overlap) {
            const SatResult was = obb_sat(from->inflated(kSkin), other);
            if (was.overlap && sat.depth <= was.depth + 1e-9) return;
        }
        free = false;
        if (hit && (hit->body < 0 || sat.depth > hit->sat.depth)) *hit = {static_cast<int>(j), sat};
    });
    return free;
}

void World::commit(int i) {
    Vehicle& v = vehicles_[i];
    const ClassSpec& sp = *v.spec;
    const Edge& e = net.edges[v.edge];
    v.age += kDt;

    if (v.immobile()) {
        v.v = v.a = v.v_lat = v.yaw_rate = 0;
        return;
    }

    if (v.after_you > 0) v.accel_cmd = std::min(v.accel_cmd, v.v > 0 ? -2.0 : 0.0);
    // --- longitudinal: brakes bite faster than engines pull
    v.a = approach(v.a, v.accel_cmd, (v.accel_cmd < v.a ? 45.0 : 9.0) * kDt);
    const double v0 = v.v;
    v.v = std::max(0.0, v.v + v.a * kDt);
    if (v.reverse > 0 && v.v < 0.3) {  // backing off from a wedge, still through the gate
        v.reverse -= kDt;
        const Vehicle old = v;
        v.v = 0;
        // Straighten up while rolling back, or the next attempt fails the same way.
        const double lr = sp.wheelbase / 2, step = 0.6 * kDt;
        const double most = step / sp.turn_radius;
        const double straighten = std::clamp(v.heading_err, -most, most);
        // The ribbon continues straight behind its start, so rolling back over a
        // stop line is fine; rolling back out of the world is not.
        const double limit = e.incoming.empty() ? v.half_length() : -4.0;
        bool rolled = false;
        Hit behind;
        for (double turn : {straighten, 0.0, -most, most}) {
            const double yaw = old.pose.yaw + turn;
            v.edge = old.edge;
            v.s = old.s;
            settle(v, old.pose.p - old.obb.u * (lr + step) + heading(yaw) * lr, yaw);
            if ((rolled = v.s >= limit && pose_is_free(v.obb, i, &behind, &old.obb))) break;
        }
        if (!rolled) {
            const bool edge_of_world = v.s < limit;
            v = old;
            // No room behind: ask whoever is there to make some, and keep trying.
            Vehicle* w = behind.body >= 0 && behind.body < static_cast<int>(vehicles_.size()) ? &vehicles_[behind.body] : nullptr;
            const Edge* on = w ? &net.edges[w->edge] : nullptr;
            const bool to_ring = on && !on->connector && on->circle < 0 && on->start_junction >= 0 && net.junctions[on->start_junction].circle >= 0 && w->s < w->half_length() + 2;  // nobody is pushed back onto a roundabout
            if (edge_of_world || !w || w->immobile() || w->v > 0.3 || to_ring) v.reverse = 0;
            else if (w->reverse <= 0 && v.reverse > 0.5) w->reverse = v.reverse - 0.2;
        } else if (e.connector && v.s < -1.0) {
            // Out of the junction again, on the street it came from.
            const Edge& from = net.edges[e.from];
            for (std::size_t k = 0; k < from.links.size(); ++k) {
                if (from.links[k].to != e.id) continue;
                const double off = from.links[k].offset;
                v.edge = from.id;
                v.link = static_cast<int>(k);
                v.s += from.length();
                v.d_target += off;
                v.merge_d += off;
                settle(v, v.pose.p, v.pose.yaw);
                break;
            }
        }
        v.v = v.a = v.v_lat = v.yaw_rate = 0;
        return;
    }
    if (v.v == 0.0 && v.a < 0) v.a = 0;
    if (v.v < 0.03 && v.accel_cmd <= 0.05) v.v = 0;

    if (v.v <= 0.0) {
        v.v_lat = v.yaw_rate = 0;
    } else {
        // --- steering: pure pursuit from the rear axle. The rear axle can only
        // roll along the heading, so a tail tracks inwards in a bend and never
        // swings out into a neighbour.
        const double lr = sp.wheelbase / 2;
        const Vec2 rear = v.pose.p - v.obb.u * lr;
        const double sr = v.s - lr;
        const Frame road = e.spine.frame(sr, 0);
        const double dr = (rear - road.p).dot(road.u.right());
        const bool heavy = sp.length > 7;
        const double ahead = std::max(heavy ? 6.2 : (v.cls == VehicleClass::Motorbike ? 1.7 : 3.4), v.v * (heavy ? 0.75 : 0.6));
        const double agility = 0.75 + 0.5 * v.boldness;
        const double drift = sp.lateral_speed * agility * ahead / std::max(v.v, 1.6);
        // Long vehicles keep their rear wheels to the inside so the nose, which
        // swings wide, stays out of the next lane.
        const double inside = heavy ? std::clamp(e.spine.curvature(v.s) * 7.0, -0.8, 0.8) : 0.0;
        const Vec2 aim = point_ahead(v, sr + ahead, dr + std::clamp(v.d_target - inside - dr, -drift, drift));
        const Vec2 to = aim - rear;
        double curve = 2.0 * v.obb.u.cross(to) / std::max(1.0, to.dot(to));  // counter-clockwise positive
        const double grip = 6.0 * (settings.rain ? 0.7 : 1.0) / std::max(0.5, v.v * v.v);
        const double limit = std::min(1.0 / sp.turn_radius, std::max(grip, std::abs(e.spine.curvature(v.s)) * 1.3));
        curve = std::clamp(curve, -limit, limit);
        v.steer = approach(v.steer, std::atan(curve * sp.wheelbase), (heavy ? 1.8 : 3.2) * kDt);
        const double turn = std::tan(v.steer) / sp.wheelbase * v.v * kDt;
        const double yaw0 = v.pose.yaw;
        const Vec2 roll = heading(yaw0 + turn / 2) * (v.v * kDt);

        const Vehicle old = v;
        const auto attempt = [&](Vec2 rear_step, double yaw_step, Hit* hit) {
            v.edge = old.edge;
            v.s = old.s;
            const double yaw = yaw0 + yaw_step;
            settle(v, rear + rear_step + heading(yaw) * lr, yaw);
            return pose_is_free(v.obb, i, hit, &old.obb);
        };

        Hit hit;
        bool moved = attempt(roll, turn, &hit);
        if (!moved) {
            // Alongside a cone, a wreck or someone waiting, straight on slides past; any steering would press a corner into them.
            const bool fixed = hit.body >= static_cast<int>(vehicles_.size()) || (hit.body >= 0 && vehicles_[hit.body].immobile());
            const bool beside = hit.body >= 0 && !fixed && vehicles_[hit.body].v < 0.3 && std::abs(hit.sat.normal.dot(old.obb.u)) < 0.3;
            if ((fixed || beside) && v.v < 3.0) moved = attempt(heading(yaw0) * (v.v * kDt), 0, nullptr);
            for (double k : {0.5, 0.2}) {
                if (moved) break;
                if ((moved = attempt(roll * k, turn * k, nullptr))) break;
            }
            // At walking pace, steer round what we are touching instead of into it.
            if (!moved && v.v < 3.0) {
                for (double k : {0.35, -0.35, 0.7, -0.7, 1.0, -1.0}) {
                    const double st = std::atan(std::clamp(curve + k * limit, -limit, limit) * sp.wheelbase);
                    const double pace = std::min(v.v, 0.8) * kDt;
                    const double tw = std::tan(st) / sp.wheelbase * pace;
                    if ((moved = attempt(heading(yaw0 + tw / 2) * pace, tw, nullptr))) { v.steer = approach(v.steer, st, 6.0 * kDt); break; }
                }
            }
            // Slide: drop the part of the motion that goes into the contact.
            if (!moved && hit.body >= 0) {
                const double into = roll.dot(hit.sat.normal);
                moved = attempt(into < 0 ? roll - hit.sat.normal * into : roll, 0, nullptr);
            }
            if (!moved) {
                v.edge = old.edge; v.s = old.s; v.d = old.d;
                v.heading_err = old.heading_err;
                v.pose = old.pose;
                v.obb = old.obb;
            }
            // Velocity damping: keep only the speed that was really achieved.
            const double got = (v.pose.p - old.pose.p).norm() / kDt;
            const double lost = v.v - got;
            if (got < 0.12 && v.accel_cmd > 0.2) v.wedged += kDt;  // pushing, but going nowhere
            v.touching = hit.body >= 0 && hit.body < static_cast<int>(vehicles_.size()) ? vehicles_[hit.body].id : 0;
            const double other_v = hit.body >= 0 && hit.body < static_cast<int>(vehicles_.size()) ? vehicles_[hit.body].v : 0.0;
            v.v = std::min(v.v, got);
            if (!moved) v.a = std::min(v.a, 0.0);  // a way round was found: keep pulling
            if (lost > 1.0) {
                ++stats_.interventions;
                if (settings.incidents && lost > 3.0 && std::abs(v0 - other_v) > 3.0) crash(i, hit.body);
            }
        }
        if (v.v > 0.5) v.touching = 0;
        v.yaw_rate = wrap_angle(v.pose.yaw - yaw0) / kDt;
        v.v_lat = v.edge == old.edge ? (v.d - old.d) / kDt : 0.0;
        if (v.edge != old.edge) {
            const Link& l = net.edges[old.edge].links[old.link];
            v.d_target -= l.offset;
            v.merge_d -= l.offset;
            v.merge_want = 0;
            if (!net.edges[v.edge].connector) v.wait = 0;
            choose_link(v);
        }
    }

    // --- secondary motion: springs that only the renderer looks at
    const double lateral_g = v.v * v.yaw_rate / 9.81;
    const double pitch_to = std::clamp(v.a * (v.cls == VehicleClass::Motorbike ? 0.014 : 0.009), -0.07, 0.05);
    const double roll_to = v.cls == VehicleClass::Motorbike
        ? std::clamp(-std::atan(lateral_g * 1.6) + 0.10 * v.v_lat * std::min(1.0, v.v / 4), -0.75, 0.75)  // into the bend
        : std::clamp(lateral_g * 0.16, -0.07, 0.07);
    v.body_pitch += (pitch_to - v.body_pitch) * std::min(1.0, 7 * kDt);
    v.body_roll += (roll_to - v.body_roll) * std::min(1.0, 6 * kDt);
}

void World::crash(int i, int other) {
    const auto wreck = [&](Vehicle& w) {
        if (w.immobile()) return;
        w.crashed = true;
        w.v = w.a = 0;
        w.tow_timer = 30;
    };
    wreck(vehicles_[i]);
    if (other >= 0 && other < static_cast<int>(vehicles_.size())) wreck(vehicles_[other]);
    ++stats_.crashes;
}

}  // namespace sim
