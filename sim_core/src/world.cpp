#include "sim_core/world.hpp"

namespace sim {

namespace {
constexpr double kSpawnBuffer = 0.35;  // m of clear air required around a new body
constexpr double kStuckAfter = 15.0;   // s
constexpr double kFaceToFace = 2.5;    // s after which one of two who stand in each other's way backs off
constexpr double kAfterYou = 6.0;      // s that whoever has backed off waits for the other
constexpr double kOverlapTolerance = 1e-3;

int draw_class(Rng& rng, const Mix& mix) {
    double total = 0;
    for (double w : mix) total += std::max(0.0, w);
    if (total <= 0) return static_cast<int>(VehicleClass::Car);
    double r = rng.uniform() * total;
    for (int c = 0; c < kClassCount; ++c) {
        r -= std::max(0.0, mix[c]);
        if (r < 0) return c;
    }
    return static_cast<int>(VehicleClass::Car);
}
}  // namespace

// ------------------------------------------------------------- lifecycle ----

void World::start() {
    net.finalize();
    hash_.set_bounds(net.bounds());
    on_edge_.assign(net.edges.size(), {});
    occupants_.assign(net.edges.size(), {});
    approaching_.assign(net.edges.size(), {});
    rebuild_hash();
}

void World::rebuild_hash() {
    boxes_.clear();
    for (const Vehicle& v : vehicles_) boxes_.push_back(Aabb::of(v.obb));
    for (const Obstacle& o : obstacles_) boxes_.push_back(Aabb::of(o.obb));
    hash_.rebuild(boxes_);
    for (auto& l : on_edge_) l.clear();
    for (int i = 0; i < static_cast<int>(vehicles_.size()); ++i) on_edge_[vehicles_[i].edge].push_back(i);
}

void World::tick() {
    update_roads();
    update_errands();
    update_environment();
    update_sirens();
    for (SpawnZone& z : zones_) run_zone(z);

    rebuild_hash();
    update_junctions();
    request_grants();

    const int n = static_cast<int>(vehicles_.size());
    for (int i = 0; i < n; ++i)
        if ((stats_.ticks + vehicles_[i].id) % 6 == 0 || vehicles_[i].age < kDt) plan_lateral(i);
    for (int i = 0; i < n; ++i) perceive(i);
    for (int i = 0; i < n; ++i) commit(i);

    finish_tick();
    ++stats_.ticks;
    time_ = static_cast<double>(stats_.ticks) * kDt;
}

void World::update_environment() {
    for (Signal& s : net.signals) {
        const int n = static_cast<int>(s.phases.size());
        const double green = s.phases[s.phase].green * s.time_scale;
        // A siren on an approach: keep its green, or end somebody else's early.
        // A siren gets its green, but not for ever: if it is stuck in the queue the
        // other approaches must have a turn, or the queue it is in never clears.
        s.preempt_rest = std::max(0.0, s.preempt_rest - kDt);
        if (s.preempt_group < 0) s.preempt_used = std::max(0.0, s.preempt_used - kDt);
        else if (s.preempt_rest > 0) s.preempt_group = -1;
        else if ((s.preempt_used += kDt) > 25) { s.preempt_used = 0; s.preempt_rest = 35; s.preempt_group = -1; }
        if (s.preempt_group >= 0 && !s.locked) {
            if (s.group_in_phase(s.preempt_group, s.phase)) { if (s.t < green) s.t = std::min(s.t, green - 1.0); }
            else if (s.t < green && s.t > 2.0) s.t = green;
        }
        if (s.locked && s.t < green) continue;
        s.t += kDt;
        if (s.t < s.phase_length(s.phase)) continue;
        s.t = 0;
        s.phase = (s.phase + 1) % n;
        if (s.preempt_group >= 0)
            for (int k = 0; k < n; ++k)
                if (s.group_in_phase(s.preempt_group, k)) { s.phase = k; break; }
    }
    for (Crosswalk& c : net.crosswalks) {
        c.t += kDt;
        if (c.t >= c.period) c.t = 0;
    }
}

void World::update_sirens() {
    for (Signal& s : net.signals) s.preempt_group = -1;
    for (Vehicle& v : vehicles_) { v.siren_side = 0; v.siren_gap = 1e9; }
    for (const Vehicle& a : vehicles_) {
        if (!a.siren || a.immobile()) continue;
        const Edge& e = net.edges[a.edge];
        if (!e.connector && e.end_junction >= 0 && a.link >= 0 && e.length() - a.s < 130) {
            const int sig = net.junctions[e.end_junction].signal;
            const int g = net.edges[e.links[a.link].to].signal_group;
            if (sig >= 0 && g >= 0) net.signals[sig].preempt_group = g;
        }
        // Everyone ahead on the siren's route within earshot makes room.
        int edge = a.edge, link = a.link;
        double base = -a.s;
        while (base < 70) {
            const Edge& on = net.edges[edge];
            for (int j : on_edge_[edge]) {
                if (j >= static_cast<int>(vehicles_.size())) continue;  // list is one tick old
                Vehicle& w = vehicles_[j];
                const double gap = base + w.s;
                if (w.siren || w.edge != edge || gap < -2 || gap > 70 || on.connector) continue;
                if (gap < w.siren_gap) {
                    w.siren_gap = gap;
                    double lo, hi;
                    on.bounds(w.s, lo, hi);
                    w.siren_side = w.d >= (lo + hi) / 2 ? 1 : -1;
                }
            }
            if (link < 0) break;
            base += on.length();
            edge = on.links[link].to;
            link = a.dest >= 0 ? net.next_link(edge, a.dest, a.heavy()) : -1;
        }
    }
}

// ----------------------------------------------------------------- birth ----

int World::pick_dest(int edge, const std::vector<int>& allowed, bool heavy) {
    const auto& pool = allowed.empty() ? net.sinks() : allowed;
    const int street = adaptive ? street_of(edge) : -1;
    std::vector<int> ok;
    for (int s : pool)
        if (s == edge || (net.next_link(edge, s) >= 0 && (street < 0 || street_of(s) != street))) ok.push_back(s);
    // Straight back out of the street it came from only if there is nothing else.
    if (ok.empty()) for (int s : net.sinks()) if (net.next_link(edge, s) >= 0) ok.push_back(s);
    // Trucks and buses leave by a proper road when there is one.
    if (heavy && std::any_of(ok.begin(), ok.end(), [&](int s) { return net.edges[s].rank >= 2.6; }))
        std::erase_if(ok, [&](int s) { return net.edges[s].rank < 2.6; });
    if (ok.empty()) return -1;
    double total = 0;
    for (int s : ok) total += net.edges[s].pull;
    double r = rng_.uniform() * total;
    for (int s : ok) if ((r -= net.edges[s].pull) < 0) return s;
    return ok.back();
}

void World::choose_link(Vehicle& v) {
    const Edge& e = net.edges[v.edge];
    if (v.after >= 0 && v.edge == v.dest) { v.dest = v.after; v.after = -1; }  // here: what comes next is the way out
    v.link = e.links.empty() ? -1 : (v.dest >= 0 ? net.next_link(v.edge, v.dest, v.heavy()) : 0);
    if (v.link < 0 && !e.links.empty()) {
        if (v.after >= 0) { leave_berth(v); v.after = -1; }  // the place it was heading for cannot be reached any more
        v.dest = pick_dest(v.edge, {}, v.heavy());
        v.link = v.dest >= 0 ? net.next_link(v.edge, v.dest, v.heavy()) : 0;
        for (std::size_t k = 0; v.dest < 0 && k < e.links.size(); ++k) if (net.enterable(e.links[k].to)) v.link = static_cast<int>(k);
    }
    v.misaligned_ticks = 0;
    // A bus about to turn left stays out of the kerbside stop.
    const bool left_next = v.link >= 0 && e.links[v.link].turn == Turn::Left;
    if (v.bus_stop >= 0 && (left_next || net.bus_stops[v.bus_stop].edge != v.edge)) v.bus_stop = -1;
    if (v.cls == VehicleClass::Bus && !e.connector && v.bus_stop < 0 && !left_next)
        for (int b : e.stops)
            if (net.bus_stops[b].s > v.s + 30) { v.bus_stop = b; v.dwell = 0; break; }
}

Vehicle World::make_vehicle(VehicleClass cls, int edge, double s, double d, double heading_err) {
    Vehicle v;
    v.cls = cls;
    v.spec = &spec_of(cls);
    v.edge = edge;
    v.s = s;
    v.d = v.d_target = d;
    v.heading_err = heading_err;
    v.siren = v.rescue();
    place(v);
    return v;
}

bool World::can_drop(VehicleClass cls, int edge, double s, double d, double heading_err) const {
    if (edge < 0 || edge >= static_cast<int>(net.edges.size())) return false;
    const Edge& e = net.edges[edge];
    if (e.flow != Flow::Open) return false;
    const ClassSpec& sp = spec_of(cls);
    double lo, hi;
    e.bounds(s, lo, hi);
    if (s < sp.length / 2 || s > e.length() - sp.length / 2) return false;
    const double hw = sp.length / 2 * std::abs(std::sin(heading_err)) + sp.width / 2 * std::abs(std::cos(heading_err));
    if (d - hw < lo - 0.05 || d + hw > hi + 0.05) return false;
    const Pose p = e.spine.eval(s, d);
    const Obb box{p.p, heading(p.yaw - heading_err), sp.length / 2, sp.width / 2, p.z};
    // Bodies may have been added since the hash was built, so check them all.
    const Obb mine = box.inflated(kSpawnBuffer);
    for (const Vehicle& v : vehicles_) if (obb_sat(mine, v.obb).overlap) return false;
    for (const Obstacle& o : obstacles_) if (obb_sat(mine, o.obb).overlap) return false;
    return true;
}

uint32_t World::drop(VehicleClass cls, int edge, double s, double d, double speed, double heading_err) {
    if (!can_drop(cls, edge, s, d, heading_err)) return 0;
    Vehicle v = make_vehicle(cls, edge, s, d, heading_err);
    v.id = next_id_++;
    v.speed_factor = rng_.range(0.86, 1.08);
    v.boldness = rng_.uniform();
    v.paint = static_cast<float>(rng_.uniform());
    v.dest = pick_dest(edge, {}, v.heavy());
    v.v = std::clamp(speed, 0.0, v.spec->v_max);
    choose_link(v);
    vehicles_.push_back(v);
    ++stats_.spawned;
    return v.id;
}

bool World::try_spawn(SpawnZone& z, VehicleClass cls) {
    const ClassSpec& sp = spec_of(cls);
    const Edge& e = net.edges[z.edge];
    const double hl = sp.length / 2, hw = sp.width / 2;
    if (z.s1 - z.s0 < sp.length || z.d1 - z.d0 < sp.width) return false;

    const double s = z.entrance ? z.s0 + hl : rng_.range(z.s0 + hl, z.s1 - hl);
    double d;
    if (cls == VehicleClass::Motorbike) {
        d = rng_.range(z.d0 + hw, z.d1 - hw);
    } else {
        // Larger vehicles appear in a painted lane when the zone contains one.
        d = e.lane_center(static_cast<int>(rng_.uniform() * e.lanes));
        d = std::clamp(d, z.d0 + hw, z.d1 - hw);
    }
    if (!can_drop(cls, z.edge, s, d)) return false;

    // Enter at a speed that leaves a safe distance both ways.
    double speed = z.entrance ? std::min(sp.v_max, e.speed_limit * 0.9) : 4.0;
    for (const Vehicle& w : vehicles_) {
        if (w.edge != z.edge || std::abs(w.d - d) > hw + w.half_width() + 0.3) continue;
        const double gap = std::abs(w.s - s) - hl - w.half_length();
        if (w.s > s) speed = std::min(speed, std::sqrt(w.v * w.v * 0.8 + 2 * sp.b_comfort * 0.6 * std::max(0.0, gap - 1.0)));
        else if (w.v * w.v - speed * speed > 2 * w.spec->b_comfort * std::max(0.0, gap - 1.0)) return false;
    }
    if (z.entrance && speed < 2.0) return false;

    const uint32_t id = drop(cls, z.edge, s, d, speed);
    if (!id) return false;
    Vehicle& v = vehicles_.back();
    v.dest = pick_dest(z.edge, z.dests, v.heavy());
    attract(v);
    choose_link(v);
    ++z.spawned[static_cast<std::size_t>(cls)];
    return true;
}

void World::run_zone(SpawnZone& z) {
    if ((!z.active && z.burst <= 0) || net.edges[z.edge].flow != Flow::Open) return;
    if (z.active) z.due = std::min(z.due + z.rate * (z.entrance ? settings.demand : 1.0) / 60.0 * kDt, 6.0);
    if (z.due < 1.0 && z.burst <= 0) return;
    if (z.blocked_ticks > 0) { --z.blocked_ticks; return; }  // retry a few times a second, not every tick
    if (ring_full(net.edges[z.edge].circle)) return;
    if (z.pending_class < 0) z.pending_class = draw_class(rng_, z.mix);
    bool done = false;
    for (int k = 0; k < 6 && !done; ++k) done = try_spawn(z, static_cast<VehicleClass>(z.pending_class));
    if (done) {
        z.pending_class = -1;
        if (z.burst > 0) --z.burst; else z.due -= 1.0;
    } else {
        z.blocked_ticks = 5;
    }
}

// ----------------------------------------------------------- end of tick ----

void World::finish_tick() {
    double sum = 0;
    int counted = 0;
    for (Vehicle& v : vehicles_) {
        v.boost = std::max(0.0, v.boost - kDt);
        if (v.assist > 0) v.assist -= kDt;
        if (!v.immobile()) { sum += v.v; ++counted; }
    }
    stats_.mean_speed = counted ? sum / counted : 0;
    update_kpi();

    watchdogs();

    // Departures: past the end of a ribbon that leads nowhere.
    const auto gone = [&](const Vehicle& v) {
        return (net.edges[v.edge].links.empty() && v.s > net.edges[v.edge].length() - 0.5) ||
               (v.immobile() && v.tow_timer < 0);
    };
    for (const Vehicle& v : vehicles_)
        if (gone(v) && !v.immobile()) { ++stats_.completed; completions_.push_back(time_); }
    vehicles_.erase(std::remove_if(vehicles_.begin(), vehicles_.end(), gone), vehicles_.end());

    while (!completions_.empty() && completions_.front() < time_ - 60) completions_.pop_front();
    stats_.throughput = completions_.size() * 60.0 / std::clamp(time_, 10.0, 60.0);
}

void World::update_kpi() {
    double speed = 0, lost = 0, slow = 0;
    int n = 0;
    for (Vehicle& v : vehicles_) {
        if (v.immobile() || v.dwell > 0) continue;
        const double free = std::max(1.0, std::min(net.edges[v.edge].speed_limit, v.spec->v_max));
        v.lost += std::max(0.0, 1.0 - v.v / free) * kDt;
        if (stats_.ticks % 30) continue;
        ++n;
        speed += v.v;
        lost += v.lost;
        slow += v.v < 2.8;  // 10 km/h
    }
    if (stats_.ticks % 30) return;
    if (n) samples_.push_back({speed / n, lost / n, slow / n});
    if (samples_.size() > 60) samples_.pop_front();
    kpi_ = {};
    for (const Sample& s : samples_) { kpi_.speed += s.speed * 3.6; kpi_.delay += s.lost; kpi_.congested += s.slow; }
    const double k = 1.0 / std::max<std::size_t>(1, samples_.size());
    kpi_.speed *= k; kpi_.delay *= k; kpi_.congested *= k;
    kpi_.span = samples_.size() / 2.0;
    const auto recent = std::count_if(completions_.begin(), completions_.end(), [&](double t) { return t > time_ - 30; });
    kpi_.throughput = recent * 60.0 / std::clamp(time_, 5.0, 30.0);
}

// Is `w` standing on another street of this junction, where our turn cuts close?
// It may be lawful there for minutes, so waiting for it to go is no plan.
bool World::sweeps_past(const Vehicle& v, const Vehicle& w) const {
    const Edge& path = net.edges[v.edge];
    return path.connector && !net.edges[w.edge].connector && w.edge != path.to;
}

// Is this the vehicle that the others are waiting for? Squeezing forward from
// the middle of a queue only wedges it, so just the head (or, where everybody
// waits in a ring, everybody) gets help.
bool World::heads_queue(const Vehicle& v) const {
    const int n = static_cast<int>(vehicles_.size());
    const Vehicle* p = &v;
    for (int hop = 0; hop < 64; ++hop) {
        const int b = p->threat.body;
        if (hop == 0 && p->threat.kind == ThreatKind::Vehicle && b >= 0 && b < n && sweeps_past(v, vehicles_[b])) return true;
        if (p->threat.kind == ThreatKind::Yield && p->waiting_for) {
            // Held by right of way rather than by a bumper: a link all the same.
            const Vehicle* w = find(p->waiting_for);
            if (!w) return p == &v;
            p = w;
        } else if (p->threat.kind != ThreatKind::Vehicle || b < 0 || b >= n || vehicles_[b].id != p->threat.id) {
            return p == &v;
        } else {
            p = &vehicles_[b];
        }
        if (p->v > 0.3 || p->immobile()) return hop == 0 && p->immobile();
        if (p == &v) return true;
    }
    return false;
}

// Is v waiting for somebody who, at the end of the chain, is waiting for v?
bool World::in_a_circle(const Vehicle& v) const {
    const int n = static_cast<int>(vehicles_.size());
    const Vehicle* p = &v;
    for (int hop = 0; hop < 64; ++hop) {
        const int b = p->threat.body;
        if (p->threat.kind == ThreatKind::Yield && p->waiting_for) p = find(p->waiting_for);
        else if (p->threat.kind == ThreatKind::Vehicle && b >= 0 && b < n && vehicles_[b].id == p->threat.id) p = &vehicles_[b];
        else return false;
        if (!p || p->v > 0.3) return false;
        if (p == &v) return true;
    }
    return false;
}

void World::watchdogs() {
    const int n = static_cast<int>(vehicles_.size());
    // Live overlap check on the committed state, with the exact boxes.
    for (Vehicle& v : vehicles_) v.alert = false;
    for (int i = 0; i < n; ++i) {
        Aabb area = Aabb::of(vehicles_[i].obb);
        area.x0 -= 1; area.y0 -= 1; area.x1 += 1; area.y1 += 1;
        hash_.query(area, [&](uint32_t ju) {
            const int j = static_cast<int>(ju);
            if (j <= i) return;
            const SatResult r = obb_sat(vehicles_[i].obb, body_obb(j));
            if (!r.overlap || r.depth <= kOverlapTolerance) return;
            ++stats_.overlaps;
            stats_.worst_overlap = std::max(stats_.worst_overlap, r.depth);
            vehicles_[i].alert = true;
            last_overlap_ = {vehicles_[i].id, j < n ? vehicles_[j].id : obstacles_[j - n].id, r.depth, time_};
            if (j < n) vehicles_[j].alert = true;
        });
    }

    for (Vehicle& v : vehicles_) {
        if (v.immobile()) {
            v.state = v.crashed ? State::Crashed : State::Stalled;
            if (v.tow_timer > 0 && (v.tow_timer -= kDt) <= 0) v.tow_timer = -1;
            continue;
        }
        // Missed the lane for the planned turn: take whichever turn this lane allows.
        const Edge& e = net.edges[v.edge];
        if (!e.connector && v.link >= 0 && e.links.size() > 1 && v.v < 0.8 && e.length() - v.s - v.half_length() < 60) {
            const auto fits = [&](const Link& l) {
                return std::abs(v.d - l.offset) < net.edges[l.to].width / 2 - v.half_width() + 0.6;
            };
            if (fits(e.links[v.link])) v.misaligned_ticks = 0;
            else if (++v.misaligned_ticks == kGiveUpLane) {
                // The turn nearest to where we stand. Astride two lanes none may fit;
                // request_grants() then lets us enter as we are.
                std::size_t best = v.link;
                for (std::size_t k = 0; k < e.links.size(); ++k)
                    if (net.enterable(e.links[k].to) && std::abs(v.d - e.links[k].offset) < std::abs(v.d - e.links[best].offset) - 0.3) best = k;
                const bool leads = net.next_link(e.links[best].to, v.dest, v.heavy()) >= 0;
                if (static_cast<int>(best) != v.link && (leads || !adaptive || !v.siren)) {  // a siren does not give up its call
                    v.link = static_cast<int>(best);
                    // On a map there is usually another way to the same place.
                    if (!adaptive || !leads) {
                        if (v.after >= 0) { leave_berth(v); v.after = -1; }
                        v.dest = pick_dest(e.links[best].to, {}, v.heavy());
                    }
                    v.d_target = std::clamp(v.d_target, e.links[best].offset - 0.5, e.links[best].offset + 0.5);
                }
            }
        }
        // Pressed against something and getting nowhere: back off a little.
        if (v.v > 0.6) v.wedged = 0;
        if (v.wedged > 1.5 + v.boldness) {
            v.wedged = 0;
            ++stats_.assists;
            // The smaller of the two gives way; if that did not help, the other. (Twice each:
            // someone caught between two neighbours touches them in turn.)
            Vehicle* w = nullptr;
            for (Vehicle& q : vehicles_) if (q.id == v.touching) w = &q;
            const bool other = w && !w->immobile() && w->v < 0.3 && w->reverse <= 0 && (w->spec->length < v.spec->length) != (v.wedge_count / 2 % 2 == 1);
            Vehicle& back = other ? *w : v;
            back.reverse = 2.4;
            if (w && !w->immobile()) {
                // Backing off is of no use if both then push on again at once.
                Vehicle& on = other ? v : *w;
                back.touching = on.id;
                back.after_you = kAfterYou;
                back.assist = on.after_you = 0;
                on.assist = 6.0;
            }
            ++v.wedge_count;
        }
        if (v.v > 2.5) v.wedge_count = 0;
        if (v.after_you > 0 && v.reverse <= 0) {
            const Vehicle* w = find(v.touching);
            v.after_you -= kDt;
            if (!w || (w->pose.p - v.pose.p).norm() > w->half_length() + v.half_length() + 1.5) v.after_you = 0;  // gone
        }

        // Deadlock breaker: tighter margins and a turn out of order for a while.
        if (v.v < 0.1 && !v.lawful_wait) v.stuck_time += kDt;
        else if (v.v > 0.8 || v.lawful_wait) v.stuck_time = 0;
        // Creeping along with a queue is progress, however slow. (Backing off from
        // a wedge covers less than this, so it does not count.)
        if (v.stuck_time <= kDt) v.stuck_at = v.pose.p;
        else if ((v.pose.p - v.stuck_at).norm() > 2.0) v.stuck_time = 0;
        const int b = v.threat.body;
        Vehicle* w = v.threat.kind == ThreatKind::Vehicle && b >= 0 && b < n ? &vehicles_[b] : nullptr;
        // Two who stand in each other's way see that at once. It will not get better by itself.
        // The same goes for somebody who gives way to those behind us, right in our path.
        const bool close = v.threat.gap < std::max(1.5, v.spec->gap_long + 0.3);
        const auto face_to_face = [&] {
            if (!w || w->edge == v.edge || w->v > 0.1 || !close || w->reverse > 0 || w->after_you > 0 || v.after_you > 0) return false;
            return w->threat.kind == ThreatKind::Vehicle ? w->threat.id == v.id : w->threat.kind == ThreatKind::Yield && in_a_circle(v);
        };
        if (v.assist <= 0 && ((v.stuck_time > kStuckAfter && heads_queue(v)) || (v.stuck_time > kFaceToFace && face_to_face()))) {
            if (w && !w->immobile() && w->v < 0.3 && sweeps_past(v, *w)) {
                // They stand at their line, a little too far out for our turn: they roll back, we squeeze by.
                w->reverse = 4.0;
                v.assist = 6.0;
            } else if (w && w->edge != v.edge && close && ((w->threat.kind == ThreatKind::Vehicle && w->threat.id == v.id) || (w->threat.kind == ThreatKind::Yield && in_a_circle(v)))) {
                // Nose to nose across a junction, each waiting for the other: whoever is
                // less far into it backs out, and the other one is helped through.
                const auto into = [&](const Vehicle& q) {
                    const Edge& on = net.edges[q.edge];
                    if (on.connector) return q.s;
                    if (on.start_junction < 0 && q.s < q.spec->length + 2) return 1000 + q.s;  // just came onto the map: no room to back out
                    return q.s < q.half_length() && on.start_junction >= 0 ? 1000 + q.s : q.s - on.length();  // all but through
                };
                Vehicle& back = into(v) < into(*w) ? v : *w;
                Vehicle& on = &back == &v ? *w : v;
                back.reverse = 3.0;
                back.touching = on.id;
                back.after_you = kAfterYou;
                back.assist = on.after_you = 0;
                on.reverse = 0;
                on.assist = 6.0;
            } else {
                const bool solid = v.threat.kind == ThreatKind::Obstacle || (w && w->immobile());
                // Turned out to pass a blockage, with the nose in the way of someone beside us
                // who is in turn in our way: straighten up and let them go first.
                Vehicle* beside = nullptr;
                if (solid && v.merge_want != 0)
                    for (int j : on_edge_[v.edge]) {
                        Vehicle& q = vehicles_[j];
                        if (q.threat.kind == ThreatKind::Vehicle && q.threat.id == v.id && q.v < 0.3 && (q.d - v.d) * v.merge_want > 0.6 * (q.half_width() + v.half_width())) beside = &q;
                    }
                if (beside) {
                    v.reverse = 3.0;
                    beside->reverse = 0;
                    beside->assist = 6.0;
                } else {
                    v.assist = 6.0;
                    if (w && v.threat.gap < 0.5) v.reverse = 1.2;
                    if (solid && v.threat.gap < std::max(3.0, 0.5 * v.spec->length)) v.reverse = 3.0;  // too close to steer round it
                }
            }
            v.stuck_time = std::max(0.0, v.stuck_time - 5.0);
            ++stats_.assists;
        }

        // A gap nobody has taken after a few seconds is not going to be taken.
        if (v.courtesy < 0) v.courtesy = std::min(0.0, v.courtesy + kDt);
        else if (v.threat.kind == ThreatKind::Merge && v.v < 0.5) { if ((v.courtesy += kDt) > 5) v.courtesy = -12; }
        else v.courtesy = std::max(0.0, v.courtesy - kDt * 0.5);

        const double shift = v.d_target - v.d;
        if (v.stuck_time > kStuckAfter - 5.0) v.state = State::Stuck;
        else if (v.siren_side != 0) v.state = State::EmergencyYield;
        else if (v.dwell > 0) v.state = State::BusStop;
        else if ((v.threat.kind == ThreatKind::Signal || v.threat.kind == ThreatKind::Crosswalk) && v.v < 6) v.state = State::WaitingSignal;
        else if ((v.threat.kind == ThreatKind::Yield || v.threat.kind == ThreatKind::Merge) && v.threat.gap < 25) v.state = State::Yielding;
        else if (v.accel_cmd < -1.4) v.state = State::Braking;
        else if (v.cls == VehicleClass::Motorbike && v.v > 1 && (std::abs(shift) > 0.5 || (v.threat.kind == ThreatKind::None && v.v > stats_.mean_speed * 1.3 && stats_.mean_speed < 6))) v.state = State::Filtering;
        else if (std::abs(shift) > 0.8 && v.v > 2) v.state = State::Overtaking;
        else if (v.threat.gap < 6 + 2.2 * v.v) v.state = State::Following;
        else v.state = State::Cruising;
    }
}

// ---------------------------------------------------------- user actions ----

const Vehicle* World::find(uint32_t id) const {
    for (const Vehicle& v : vehicles_) if (v.id == id) return &v;
    return nullptr;
}

void World::map_obstacle(Obstacle& o, std::size_t first) const {
    if (first == 0) o.on.clear();
    for (std::size_t k = first; k < net.edges.size(); ++k) {
        const Edge& e = net.edges[k];
        const Vec2 q = e.spine.project(o.obb.c);
        const Pose p = e.spine.eval(q.x, 0);
        if (std::abs(q.y) > e.width / 2 + o.obb.radius() || std::abs((o.obb.c - p.p).dot(heading(p.yaw))) > 1.0) continue;
        const double c = std::abs(heading(p.yaw).dot(o.obb.u)), s = std::abs(heading(p.yaw).cross(o.obb.u));
        o.on.push_back({e.id, q.x, q.y, o.obb.hl * c + o.obb.hw * s, o.obb.hl * s + o.obb.hw * c});
    }
}

uint32_t World::add_obstacle(ObstacleKind kind, Vec2 p, double yaw, bool user) {
    Obstacle o;
    o.kind = kind;
    o.yaw = yaw;
    o.user = user;
    double s, d;
    const int edge = net.locate(p, s, d, true);
    if (edge < 0) return 0;
    const bool cone = kind == ObstacleKind::Cone;
    o.obb = {p, heading(yaw), cone ? 0.22 : 0.25, cone ? 0.22 : 0.95, net.edges[edge].spine.eval(s, d).z};
    for (const Vehicle& v : vehicles_) if (obb_sat(o.obb.inflated(0.05), v.obb).overlap) return 0;
    for (const Obstacle& q : obstacles_) if (obb_sat(o.obb, q.obb).overlap) return 0;
    o.id = next_id_++;
    map_obstacle(o);
    obstacles_.push_back(o);
    rebuild_hash();
    if (user) record(true, o);
    return o.id;
}

bool World::remove_obstacle(uint32_t id) {
    for (std::size_t i = 0; i < obstacles_.size(); ++i) {
        if (obstacles_[i].id != id) continue;
        if (obstacles_[i].work >= 0) return false;  // stands there for a closed lane: open the lane instead
        const Obstacle o = obstacles_[i];
        obstacles_.erase(obstacles_.begin() + static_cast<std::ptrdiff_t>(i));
        rebuild_hash();
        if (o.user) record(false, o);
        return true;
    }
    return false;
}

uint32_t World::add_zone(int edge, double s0, double s1, double d0, double d1, double rate, const Mix& mix, bool user) {
    if (edge < 0 || edge >= static_cast<int>(net.edges.size()) || net.edges[edge].connector) return 0;
    const Edge& e = net.edges[edge];
    if (s0 > s1) std::swap(s0, s1);
    if (d0 > d1) std::swap(d0, d1);
    SpawnZone z;
    z.edge = edge;
    z.s0 = std::clamp(s0, 0.0, e.length()); z.s1 = std::clamp(s1, 0.0, e.length());
    z.d0 = std::clamp(d0, -e.width / 2, e.width / 2); z.d1 = std::clamp(d1, -e.width / 2, e.width / 2);
    if (z.s1 - z.s0 < 2.5 || z.d1 - z.d0 < 1.0) return 0;  // not even a motorbike fits
    z.rate = std::clamp(rate, 0.0, 600.0);
    z.mix = mix;
    z.id = next_id_++;
    zones_.push_back(z);
    if (user) record(true, z);
    return z.id;
}

void World::add_entrance(int edge, double rate, const Mix& mix, std::vector<int> dests) {
    const Edge& e = net.edges[edge];
    SpawnZone z;
    z.id = next_id_++;
    z.edge = edge;
    z.s0 = 0.1; z.s1 = 12.5;
    z.d0 = -e.width / 2 + 0.1; z.d1 = e.width / 2 - 0.1;
    z.rate = rate;
    z.mix = z.home = mix;
    z.entrance = true;
    z.dests = std::move(dests);
    zones_.push_back(z);
}

SpawnZone* World::zone(uint32_t id) {
    for (SpawnZone& z : zones_) if (z.id == id && !z.entrance) return &z;
    return nullptr;
}

bool World::remove_zone(uint32_t id) {
    for (std::size_t i = 0; i < zones_.size(); ++i) {
        if (zones_[i].id != id || zones_[i].entrance) continue;
        const SpawnZone z = zones_[i];
        zones_.erase(zones_.begin() + static_cast<std::ptrdiff_t>(i));
        record(false, z);
        return true;
    }
    return false;
}

bool World::set_stalled(uint32_t id, bool stalled, double tow_after) {
    for (Vehicle& v : vehicles_) {
        if (v.id != id) continue;
        v.stalled = stalled;
        v.crashed = false;
        v.tow_timer = stalled ? tow_after : 0;
        if (stalled) v.v = v.a = v.v_lat = 0;
        return true;
    }
    return false;
}

bool World::toggle_stall(uint32_t id) {
    const Vehicle* v = find(id);
    if (!v) return false;
    if (v->crashed) return remove_vehicle(id);  // a wreck does not drive off: it is towed
    return set_stalled(id, !v->stalled);
}

bool World::boost(uint32_t id) {
    for (Vehicle& v : vehicles_) if (v.id == id) { v.boost = 8; return true; }
    return false;
}

bool World::remove_vehicle(uint32_t id) {
    const auto it = std::find_if(vehicles_.begin(), vehicles_.end(), [&](const Vehicle& v) { return v.id == id; });
    if (it == vehicles_.end()) return false;
    vehicles_.erase(it);
    rebuild_hash();
    return true;
}

void World::clear_vehicles() {
    vehicles_.clear();
    rebuild_hash();
}

// ------------------------------------------------------------------ undo ----

void World::record(Edit e) {
    undo_.push_back(std::move(e));
    if (undo_.size() > 200) undo_.erase(undo_.begin());
    redo_.clear();
}

bool World::apply_edit(const Edit& e, bool forward) {
    const bool add = e.added == forward;
    if (e.kind == Edit::OnRoad) return change_road(e.id, e.road[forward]).empty();
    if (e.kind == Edit::OnJunction) return change_junction(e.id, e.junction[forward]).empty();
    if (e.kind == Edit::OnMagnet) {
        const auto it = std::find_if(magnets_.begin(), magnets_.end(), [&](const Magnet& m) { return m.id == e.magnet.id; });
        if (add == (it != magnets_.end())) return false;
        if (!add) return drop_magnet(e.magnet.id);
        put_magnet(e.magnet);
        return true;
    }
    if (e.kind == Edit::OnZone) {
        if (add) {
            SpawnZone z = e.zone;
            const int other = net.edges[z.edge].rev;  // the street may have been turned round since
            if (net.edges[z.edge].flow == Flow::Shut && other >= 0 && net.edges[other].flow == Flow::Open)
                turn_round(z.edge, other, z.edge, z.s0, z.s1, &z.d0, &z.d1);
            zones_.push_back(z);
            return true;
        }
        const auto it = std::find_if(zones_.begin(), zones_.end(), [&](const SpawnZone& z) { return z.id == e.zone.id; });
        if (it == zones_.end()) return false;
        zones_.erase(it);
        return true;
    }
    if (add) {
        // Traffic may be standing where the obstacle used to be.
        for (const Vehicle& v : vehicles_) if (obb_sat(e.obstacle.obb.inflated(0.05), v.obb).overlap) return false;
        obstacles_.push_back(e.obstacle);
    } else {
        const auto it = std::find_if(obstacles_.begin(), obstacles_.end(), [&](const Obstacle& o) { return o.id == e.obstacle.id; });
        if (it == obstacles_.end()) return false;
        obstacles_.erase(it);
    }
    rebuild_hash();
    return true;
}

bool World::undo() {
    if (undo_.empty() || !apply_edit(undo_.back(), false)) return false;
    redo_.push_back(undo_.back());
    undo_.pop_back();
    return true;
}

bool World::redo() {
    if (redo_.empty() || !apply_edit(redo_.back(), true)) return false;
    undo_.push_back(redo_.back());
    redo_.pop_back();
    return true;
}

}  // namespace sim
