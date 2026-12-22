// The round map in the corner: streets by how well they flow, zones, trouble,
// rescue vehicles and where the camera looks. Click or drag to fly there.
import { $, h, icon, press } from './dom.js';
import { F, FLAG } from '../render_3d/stream.js';
import { heatColor } from '../render_3d/heat.js';

const SIZE = 196;                             // px on the page
const css = ([r, g, b]) => `rgb(${[r, g, b].map((v) => Math.round(255 * Math.min(1, v) ** 0.45)).join()})`;

export class MiniMap {
  constructor(app) {
    this.app = app;
    this.heading = false;                     // false: north is up
    this.canvas = h('canvas', { title: 'Click or drag to move the camera' });
    this.roads = document.createElement('canvas');
    this.turn = h('button', { title: 'North up, or turned with the camera', onclick: () => { this.heading = !this.heading; press(this.turn, this.heading); this.turn.textContent = this.heading ? '▲' : 'N'; this.stale = true; } }, 'N');
    this.fold = h('button', { id: 'radar-open', title: 'Mini-map  ( N )', onclick: () => app.act('radar') }, icon('radar'));
    $('radar').append(this.canvas, this.turn, this.fold);
    this.shown = true;
    this.stale = true;
    this.next = this.nextRoads = 0;
    let drag = false;
    this.canvas.addEventListener('pointerdown', (e) => { drag = true; this.canvas.setPointerCapture(e.pointerId); this.go(e, 0.45); });
    this.canvas.addEventListener('pointermove', (e) => { if (drag) this.go(e, 0.16); });
    for (const end of ['pointerup', 'pointercancel']) this.canvas.addEventListener(end, () => { drag = false; });
  }
  get shown() { return this.shown_; }
  set shown(on) { this.shown_ = on; $('radar').classList.toggle('folded', !on); }

  set(map) {
    this.map = map;
    const [x0, y0, x1, y1] = map.world.bounds;
    this.mid = map.real ? { x: 0, y: 0 } : { x: (x0 + x1) / 2, y: (y0 + y1) / 2 };
    this.reach = map.real ? map.world.place.radius + 6 : Math.min(340, Math.max(x1 - x0, y1 - y0) / 2 + 12);
    this.stale = true;
  }

  // What the disc shows: middle, metres from the middle to the rim, and how far it is turned.
  frame() {
    const { rig, camera } = this.app;
    if (!this.heading) return { x: this.mid.x, y: this.mid.y, reach: this.reach, turn: 0 };
    const yaw = rig.mode === 'orbit' ? rig.orbit.yaw + Math.PI : Math.atan2(...this.look());
    return { x: camera.position.x, y: -camera.position.z, reach: this.reach * 0.6, turn: Math.PI / 2 - yaw };
  }
  look() { const e = this.app.camera.matrixWorld.elements; return [e[10], -e[8]]; }      // [north, east] of the view direction
  toWorld(px, py, f = this.frame()) {
    const u = px / (SIZE / 2) - 1, v = 1 - py / (SIZE / 2), c = Math.cos(-f.turn), s = Math.sin(-f.turn);
    return { x: f.x + (u * c - v * s) * f.reach, y: f.y + (u * s + v * c) * f.reach };
  }
  toDisc(x, y, f) {
    const u = (x - f.x) / f.reach, v = (y - f.y) / f.reach, c = Math.cos(f.turn), s = Math.sin(f.turn);
    return [(u * c - v * s + 1) * SIZE / 2, (1 - (u * s + v * c)) * SIZE / 2];
  }
  go(e, seconds) {
    const b = this.canvas.getBoundingClientRect(), k = SIZE / b.width, p = this.toWorld((e.clientX - b.left) * k, (e.clientY - b.top) * k);
    this.app.glideTo(p.x, p.y, seconds);
  }

  // The street plan, north up, repainted now and then as the colours change.
  paintRoads() {
    const { map, roads } = this, px = 640, k = px / (2 * this.reach), g = roads.getContext('2d');
    if (roads.width !== px) roads.width = roads.height = px;
    g.clearRect(0, 0, px, px);
    g.lineCap = 'round';
    const line = (r, s0, s1, w) => {
      g.lineWidth = w;
      g.beginPath();
      for (let s = s0, first = true; ; s = Math.min(s1, s + 6)) { const p = r.at(s); g[first ? 'moveTo' : 'lineTo']((p.x - this.mid.x) * k + px / 2, px / 2 - (p.y - this.mid.y) * k); first = false; if (s >= s1) break; }
      g.stroke();
    };
    g.strokeStyle = '#4a5259';
    for (const r of map.ribbons) if (r.e.reverses === undefined) line(r, 0, r.e.len, Math.max(5, r.e.width * k + 3));
    for (const p of this.app.heatmap.parts) {
      g.strokeStyle = p.ribbon.e.flow === 2 && !map.turned.has(p.ribbon.e.id) ? '#2a2f34' : p.busy < 0.03 ? '#8b949b' : css(heatColor(p.speed));
      line(p.ribbon, p.s0, p.s1, Math.max(3, p.ribbon.e.width * k * 0.8));
    }
  }

  update(cars, now) {
    if (!this.shown || !this.map || now < this.next) return;
    this.next = now + 0.05;
    if (this.stale || now > this.nextRoads) { this.stale = false; this.nextRoads = now + 0.6; this.paintRoads(); }
    const { app, canvas } = this, ratio = Math.min(2, devicePixelRatio), g = canvas.getContext('2d'), f = this.frame();
    if (canvas.width !== SIZE * ratio) { canvas.width = canvas.height = SIZE * ratio; }
    g.setTransform(ratio, 0, 0, ratio, 0, 0);
    g.clearRect(0, 0, SIZE, SIZE);
    g.save();
    g.beginPath(); g.arc(SIZE / 2, SIZE / 2, SIZE / 2 - 1, 0, 7); g.clip();
    g.fillStyle = 'rgba(17,20,23,.94)'; g.fillRect(0, 0, SIZE, SIZE);
    g.save();
    g.translate(SIZE / 2, SIZE / 2); g.rotate(-f.turn); const k = SIZE / 2 / f.reach; g.scale(k, k); g.translate(this.mid.x - f.x, f.y - this.mid.y);
    g.drawImage(this.roads, -this.reach, -this.reach, 2 * this.reach, 2 * this.reach);
    g.restore();

    const pad = (r, s0, s1, colour) => {
      g.strokeStyle = colour; g.lineWidth = 6; g.lineCap = 'butt'; g.beginPath();
      for (let i = 0; i <= 6; i++) { const p = r.at(s0 + (s1 - s0) * i / 6); g[i ? 'lineTo' : 'moveTo'](...this.toDisc(p.x, p.y, f)); }
      g.stroke();
    };
    for (const { zone: z } of app.items.zones.values()) pad(this.map.ribbons[z.edge], z.s0, z.s1, '#3ddc84');
    for (const { magnet: m } of app.items.magnets.values()) pad(this.map.ribbons[m.edge], m.s0, m.s1, '#b06cff');
    const dot = (x, y, size, colour) => { const [u, v] = this.toDisc(x, y, f); g.fillStyle = colour; g.beginPath(); g.arc(u, v, size, 0, 7); g.fill(); };
    const beat = now * 1.7 % 1, throb = 0.5 + 0.5 * Math.sin(now * 5);
    for (let pass = 0; pass < 2; pass++) for (let i = 0; i < cars.count; i++) {
      const o = i * F.n, x = cars.f[o], y = cars.f[o + 1], q = cars.flags[i], bad = q & (FLAG.stalled | FLAG.crashed | FLAG.stuck), siren = q & FLAG.siren;
      if (!pass) { if (!bad && !siren) dot(x, y, 1.15, '#eef1ee'); continue; }
      if (bad) { dot(x, y, 3 + 2.5 * throb, q & FLAG.crashed ? 'rgba(255,60,45,.45)' : 'rgba(255,176,32,.45)'); dot(x, y, 2.6, q & FLAG.crashed ? '#ff4b3e' : '#ffb020'); }
      if (siren) { dot(x, y, 5.5, beat < 0.5 ? 'rgba(255,50,60,.5)' : 'rgba(60,120,255,.5)'); dot(x, y, 3, beat < 0.5 ? '#ff3b4a' : '#4c8dff'); }
      if (cars.id[i] === app.selected?.vehicle) { const [u, v] = this.toDisc(x, y, f); g.strokeStyle = '#40d8ff'; g.lineWidth = 1.6; g.beginPath(); g.arc(u, v, 5.5, 0, 7); g.stroke(); }
    }
    // The camera and what it sees; kept at the rim when it is further out.
    const [north, east] = this.look(), l = Math.hypot(north, east), at = this.toDisc(app.camera.position.x, -app.camera.position.z, f);
    const dx = at[0] - SIZE / 2, dy = at[1] - SIZE / 2, far = Math.hypot(dx, dy), most = SIZE / 2 - 7, cx = SIZE / 2 + dx * Math.min(1, most / (far || 1)), cy = SIZE / 2 + dy * Math.min(1, most / (far || 1));
    const a = -(Math.atan2(north, east) + f.turn), wide = Math.min(1.2, Math.atan(Math.tan(app.camera.fov * Math.PI / 360) * app.camera.aspect));
    if (l > 0.05) { const s = g.createRadialGradient(cx, cy, 0, cx, cy, 46); s.addColorStop(0, 'rgba(255,192,46,.55)'); s.addColorStop(1, 'rgba(255,192,46,0)'); g.fillStyle = s; g.beginPath(); g.moveTo(cx, cy); g.arc(cx, cy, 46, a - wide, a + wide); g.fill(); }
    g.fillStyle = '#ffc02e'; g.strokeStyle = '#1b1503'; g.lineWidth = 1.5; g.beginPath(); g.arc(cx, cy, 4.2, 0, 7); g.fill(); g.stroke();
    g.restore();
    g.strokeStyle = '#3b4248'; g.lineWidth = 2; g.beginPath(); g.arc(SIZE / 2, SIZE / 2, SIZE / 2 - 1, 0, 7); g.stroke();
    // North, when the map is turned.
    if (this.heading) { const n = Math.PI / 2 + f.turn; g.fillStyle = '#ffc02e'; g.font = '600 12px Bahnschrift, "Segoe UI", sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText('N', SIZE / 2 + Math.cos(n) * (SIZE / 2 - 11), SIZE / 2 - Math.sin(n) * (SIZE / 2 - 11)); }
  }
}
