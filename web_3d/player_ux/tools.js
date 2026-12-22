// What the mouse does to the world. A tool sees the pointer as a place on the
// road; the server decides what is allowed, the ghost shows its answer.
import * as THREE from '../vendor/three/three.module.js';
import { F } from '../render_3d/stream.js';
import { PLACES } from '../render_3d/items.js';
import { sentence } from './dom.js';
export { sentence };

export const TOOLS = [
  { id: 'select', name: 'Select', key: 'Esc', hint: 'Select: click a vehicle, a zone, a destination or a traffic light' },
  { id: 'zone', name: 'Spawn', key: 'Z', hint: 'Spawn: drag along a road to paint where vehicles appear' },
  { id: 'magnet', name: 'Magnet', key: 'J', hint: 'Magnet: drag along a road to paint a place that vehicles want to visit' },
  { id: 'drop', name: 'Vehicle', key: '1-7', hint: 'Vehicle: click a road to put one down. 1 to 7 pick the type' },
  { id: 'cone', name: 'Cones', key: 'O', hint: 'Cones: click for one, drag for a row' },
  { id: 'barrier', name: 'Barrier', key: 'I', hint: 'Barrier: click for one, drag for a row' },
  { id: 'stall', name: 'Stall', key: 'T', hint: 'Stall: click a vehicle to stop it dead. Click again to send it on' },
  { id: 'road', name: 'Road Edit', key: 'L', hint: 'Road Edit: click any road or intersection to modify' },
  { id: 'rescue', name: 'Emergency', key: 'U', hint: 'Emergency: click where it starts' },
  { id: 'erase', name: 'Erase', key: 'Del', hint: 'Erase: click a vehicle, zone, destination or obstacle to remove it' },
];

export class Tools {
  constructor(app) {
    this.app = app;             // {conn, camera, map, playback, items, signals, ghosts, classes, select(), toast(), changed()}
    this.id = 'select';
    this.cls = 1;
    this.kind = 'ambulance';
    this.from = null;           // where the next rescue starts
    this.drag = null;
    this.probeAt = 0;
    this.probing = false;
    this.fits = null;
    this.batches = [];          // how many edits each action made, so undo takes back a whole row
    this.undone = [];
  }

  set(id, cls) {
    if (cls !== undefined) this.cls = cls;
    this.id = id;
    this.drag = null;
    this.fits = null;
    this.from = null;
    this.over = null;
    this.app.ghosts.clear();
    this.app.outline();
    this.app.changed();
  }
  get hint() {
    if (this.id === 'rescue' && this.from) return 'Emergency: click the destination, or the same spot again to call one here from the edge of the map';
    return `${TOOLS.find((t) => t.id === this.id).hint}. Right drag to look, WASD to fly`;
  }

  // ---- what is under the pointer

  ray(ndc) {
    const r = new THREE.Raycaster();
    r.setFromCamera(ndc, this.app.camera);
    return r.ray;
  }
  // Point on the ground, following gentle hills.
  ground(ray) {
    if (ray.direction.y > -0.01) return null;
    let z = 0, p = null;
    for (let k = 0; k < 5; k++) {
      p = ray.origin.clone().addScaledVector(ray.direction, (ray.origin.y - z) / -ray.direction.y);
      z = this.app.height(p.x, p.z);
    }
    return { x: p.x, y: -p.z, z };
  }
  // Nearest vehicle whose box the ray enters.
  vehicle(ray) {
    const { playback, classes } = this.app, c = playback.out;
    let best = 0, close = Infinity;
    const o = new THREE.Vector3(), d = new THREE.Vector3();
    for (let i = 0; i < c.count; i++) {
      const k = i * F.n, s = classes[c.cls[i]], cs = Math.cos(c.f[k + F.yaw]), sn = Math.sin(c.f[k + F.yaw]);
      const dx = ray.origin.x - c.f[k], dy = -ray.origin.z - c.f[k + 1], ux = ray.direction.x, uy = -ray.direction.z;
      o.set(dx * cs + dy * sn, ray.origin.y - c.f[k + 2] - s.height / 2, -dx * sn + dy * cs);
      d.set(ux * cs + uy * sn, ray.direction.y, -ux * sn + uy * cs);
      const half = [s.length / 2 + 0.2, s.height / 2 + 0.2, s.width / 2 + 0.25];
      let t0 = 0, t1 = Infinity;
      for (const [a, b, h] of [[o.x, d.x, half[0]], [o.y, d.y, half[1]], [o.z, d.z, half[2]]]) {
        if (Math.abs(b) < 1e-9) { if (Math.abs(a) > h) t1 = -1; continue; }
        const p = (-h - a) / b, q = (h - a) / b;
        t0 = Math.max(t0, Math.min(p, q)); t1 = Math.min(t1, Math.max(p, q));
      }
      if (t0 <= t1 && t0 < close) { close = t0; best = c.id[i]; }
    }
    return best ? { id: best, distance: close } : null;
  }

  // ---- pointer

  move(ndc) {
    this.ndc = ndc.clone();
    const ray = this.ray(ndc), at = this.ground(ray), { app } = this;
    if (this.id === 'drop') this.hoverDrop(at);
    else if (this.id === 'zone') this.hoverZone(at);
    else if (this.id === 'cone' || this.id === 'barrier') this.hoverRow(at);
    else if (this.id === 'magnet') this.hoverMagnet(at);
    else if (this.id === 'road') this.hoverRoad(ray, at);
    else if (this.id === 'rescue') { const on = at && app.map.locate(at.x, at.y); app.ghosts.flags(this.from?.at ?? (on && at), this.from && on ? at : null); }
    const over = this.id === 'road' ? this.over : ['select', 'stall', 'erase'].includes(this.id) && (this.vehicle(ray) || (this.id === 'select' && app.signals.pick(ray)));
    app.cursor(over ? 'pointer' : this.id === 'select' ? '' : 'crosshair');
  }

  down(ndc) {
    this.ndc = ndc.clone();
    const ray = this.ray(ndc), at = this.ground(ray), { app } = this, on = at && app.map.locate(at.x, at.y);
    if ((this.id === 'zone' || this.id === 'magnet') && on) this.drag = { from: on };
    if (this.id === 'cone' || this.id === 'barrier') this.drag = at && { from: at };
    if ((this.id === 'zone' || this.id === 'magnet') && !on) app.toast('Start on a road');
  }

  async up(ndc) {
    const ray = this.ray(ndc), at = this.ground(ray), { app } = this, { conn } = app, drag = this.drag;
    this.drag = null;
    if (this.id === 'drop') {
      if (!at) return;
      const r = await conn.send('drop', { cls: this.cls, x: at.x, y: at.y });
      if (!r.ok) app.toast(sentence(r.error));
    } else if (this.id === 'zone') {
      if (!drag) return;
      const z = this.patch(drag.from, at);
      app.ghosts.clear();
      const r = await conn.send('zone', z);
      if (r.ok) { this.did(1); app.openZone(r.id); } else app.toast(sentence(r.error));
    } else if (this.id === 'magnet') {
      if (!drag) return;
      const { edge, s0, s1 } = this.stretch(drag.from, at);
      app.ghosts.clear();
      const r = await conn.send('magnet', { edge, s0, s1, kind: 'stadium' });
      if (r.ok) { this.did(1); app.openMagnet(r.id); } else app.toast(sentence(r.error));
    } else if (this.id === 'road') {
      const hit = this.roadAt(ray, at);
      if (hit) app.select(hit); else app.toast('Click a road or an intersection');
    } else if (this.id === 'rescue') {
      await this.call(at);
    } else if (this.id === 'cone' || this.id === 'barrier') {
      if (!drag) return;
      const kind = this.id, row = this.row(drag.from, at ?? drag.from);
      app.ghosts.clear();
      const replies = await Promise.all(row.map((p) => conn.send('obstacle', { kind, x: p.x, y: p.y, ...(row.length > 1 || kind === 'barrier' ? { yaw: p.yaw } : {}) })));
      const n = replies.filter((r) => r.ok).length;
      if (n) this.did(n);
      if (n < row.length) app.toast(n ? `${n} of ${row.length} placed; the rest had no room` : sentence(replies[0].error));
    } else {
      this.click(ray, at);
    }
  }

  async click(ray, at) {
    const { app } = this, { conn } = app, v = this.vehicle(ray), on = at && app.map.locate(at.x, at.y);
    const zone = on && app.items.zoneAt(on.edge, on.s, on.d), magnet = on && app.items.magnetAt(on.edge, on.s);
    if (this.id === 'select') {
      const light = app.signals.pick(ray);
      if (light && (!v || light.distance < v.distance)) {
        conn.send('signal', { id: light.signal, action: 'next' });
        app.select({ junction: app.map.world.signals[light.signal].junction });
      } else app.select(v ? { vehicle: v.id } : zone ? { zone: zone.id } : magnet ? { magnet: magnet.id } : null);
    } else if (this.id === 'stall') {
      if (!v) return;
      const r = await conn.send('stall', { id: v.id });
      if (!r.ok) app.toast(sentence(r.error));
    } else if (this.id === 'erase') {
      const o = at && app.items.obstacleAt(at.x, at.y);
      if (v) conn.send('remove', { id: v.id });
      else if (o) { const r = await conn.send('removeObstacle', { id: o.id }); if (!r.ok) app.toast(sentence(r.error)); else if (o.user) this.did(1); }
      else if (zone || magnet) app.remove(zone ? { zone: zone.id } : { magnet: magnet.id });
    }
  }

  // ---- roads, places and rescues

  // The junction or street under the pointer: {junction} or {road}.
  roadAt(ray, at) {
    const { map, signals } = this.app, light = signals.pick(ray);
    if (light) return { junction: map.world.signals[light.signal].junction };
    if (!at) return null;
    const on = map.locate(at.x, at.y);
    if (on) return { road: map.streetOf(on.edge) };
    let best = null, close = Infinity;
    for (const j of map.world.junctions) { const d = Math.hypot(j.x - at.x, j.y - at.y) - j.r; if (d < Math.min(3, close)) { close = d; best = j; } }
    return best && { junction: best.id };
  }
  hoverRoad(ray, at) {
    const hit = this.roadAt(ray, at), key = hit && JSON.stringify(hit);
    if (key === this.over) return;
    this.over = key;
    this.app.outline(hit);
  }
  // Whole width, and long enough for a few vehicles to stop.
  stretch(from, at) {
    const r = this.app.map.ribbons[from.edge], q = at ? r.project(at.x, at.y) : from;
    let s0 = Math.min(from.s, q.s), s1 = Math.max(from.s, q.s);
    if (s1 - s0 < 24) { const mid = (s0 + s1) / 2; s0 = mid - 12; s1 = mid + 12; }
    return { edge: from.edge, s0: Math.max(1, s0), s1: Math.min(r.e.len - 1, s1), d0: -r.half + 0.1, d1: r.half - 0.1 };
  }
  hoverMagnet(at) {
    const { app } = this, on = this.drag ? this.drag.from : at && app.map.locate(at.x, at.y);
    if (!on) { app.ghosts.clear(); return; }
    app.ghosts.zone(app.map.ribbons[on.edge], this.stretch(on, this.drag ? at : null), true, PLACES.stadium.color, true);
  }
  // First click: the start. Second: the destination, or the same place for one from the nearest edge.
  async call(at) {
    const { app } = this, on = at && app.map.locate(at.x, at.y);
    if (!on) { app.toast('Click a road'); return; }
    if (!this.from) { this.from = { at }; app.changed(); return; }
    const a = this.from.at, one = Math.hypot(a.x - at.x, a.y - at.y) < 12;
    this.from = null;
    app.ghosts.clear();
    app.changed();
    const r = await app.conn.send('dispatch', { kind: this.kind, tx: at.x, ty: at.y, ...(one ? {} : { x: a.x, y: a.y }) });
    if (!r.ok) { app.toast(sentence(r.error)); return; }
    const ride = (mode) => () => { app.select({ vehicle: r.id }); app.view(mode); };
    app.toast(`${this.kind === 'police' ? 'Police' : 'Ambulance'} Dispatched`, '', [['Ride Chase Cam', ride('chase')], ['1st-Person POV', ride('pov')]]);
  }

  // ---- previews

  hoverDrop(at) {
    const { app } = this, on = at && app.map.locate(at.x, at.y);
    if (!at) { app.ghosts.clear(); return; }
    if (!on) { app.ghosts.vehicle(this.cls, at, false); return; }
    const p = app.map.ribbons[on.edge].at(on.s, on.d);
    app.ghosts.vehicle(this.cls, p, this.fits !== false);
    const now = performance.now();
    if (this.probing || now - this.probeAt < 45) return;
    this.probing = true;
    this.probeAt = now;
    const cls = this.cls;
    app.conn.send('probe', { cls, x: p.x, y: p.y }).then((r) => {
      this.probing = false;
      if (this.id !== 'drop' || this.cls !== cls) return;
      this.fits = !!r.free;
      const a = app.map.ribbons[on.edge].at(on.s, on.d);
      if (r.ok) app.ghosts.vehicle(cls, a, r.free);
    });
  }

  // Whole lanes between where the drag began and where it is now.
  patch(from, at) {
    const { map } = this.app, r = map.ribbons[from.edge], q = at ? r.project(at.x, at.y) : { s: from.s, d: from.d };
    const w = r.e.width / r.e.lanes, lane = (d) => Math.min(r.e.lanes - 1, Math.max(0, Math.floor((d + r.half) / w)));
    let [s0, s1] = [Math.min(from.s, q.s), Math.max(from.s, q.s)];
    if (s1 - s0 < 12) { const mid = (s0 + s1) / 2; s0 = mid - 7; s1 = mid + 7; }
    s0 = Math.max(0.5, s0); s1 = Math.min(r.e.len - 0.5, s1);
    const [a, b] = [lane(from.d), lane(q.d)];
    return { edge: from.edge, s0, s1, d0: -r.half + Math.min(a, b) * w + 0.1, d1: -r.half + (Math.max(a, b) + 1) * w - 0.1 };
  }
  hoverZone(at) {
    const { app } = this;
    const on = this.drag ? this.drag.from : at && app.map.locate(at.x, at.y);
    if (!on) { app.ghosts.clear(); return; }
    app.ghosts.zone(app.map.ribbons[on.edge], this.patch(on, this.drag ? at : null), true);
  }

  row(from, to) {
    const dx = to.x - from.x, dy = to.y - from.y, len = Math.hypot(dx, dy), gap = this.id === 'cone' ? 2.4 : 2.05;
    const on = this.app.map.locate(from.x, from.y), along = on ? this.app.map.ribbons[on.edge].at(on.s).yaw : 0;
    if (len < gap) return [{ ...from, yaw: along }];
    const n = Math.min(60, Math.floor(len / gap)), yaw = Math.atan2(dy, dx) + Math.PI / 2;      // barriers stand end to end along the drag
    return Array.from({ length: n + 1 }, (_, i) => { const x = from.x + dx / len * gap * i, y = from.y + dy / len * gap * i; return { x, y, z: this.app.height(x, -y), yaw }; });
  }
  hoverRow(at) {
    const { app } = this;
    if (!at) { app.ghosts.clear(); return; }
    const row = this.drag ? this.row(this.drag.from, at) : this.row(at, at);
    app.ghosts.row(this.id, row, row.every((p) => app.field.sample(p.x, p.y) < 0));
  }

  // ---- undo

  did(n) { this.batches.push(n); this.undone.length = 0; }
  async undo() { await this.back('undo', this.batches, this.undone, 'Nothing to undo'); }
  async redo() { await this.back('redo', this.undone, this.batches, 'Nothing to redo'); }
  async back(what, from, to, none) {
    const n = from.pop() ?? 1;
    let done = 0;
    for (; done < n; done++) {
      const r = await this.app.conn.send(what);
      if (!r.ok) { if (!done) this.app.toast(r.error.startsWith('nothing') ? none : sentence(r.error)); break; }
    }
    if (done) to.push(done);
    if (done && done < n) from.push(n - done);
  }
}
