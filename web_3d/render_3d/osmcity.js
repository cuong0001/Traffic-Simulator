// The city of a real place: buildings pulled up from their outlines, parks with
// trees, water, and bus shelters where the map has a stop.
import * as THREE from '../vendor/three/three.module.js';
import { MARGIN } from './satellite.js';
import { KERB } from './surfaces.js';

const WALLS = [0xb3a998, 0xa39990, 0xc9c3b8, 0x8a5f4e, 0x94705d, 0xd2cec5, 0x7f868c, 0xb0b5b7, 0xb9a386, 0x99a39b];
const KEEP = 2.4, UNDER = 5.4;       // m between a wall and the kerb; m of room below a building that stands over a road

const hash = (n) => { const v = Math.sin(n * 127.1 + 311.7) * 43758.5453; return v - Math.floor(v); };
export function area(p) {            // signed, counter-clockwise positive
  let a = 0;
  for (let i = 0, n = p.length; i < n; i++) { const [x0, y0] = p[i], [x1, y1] = p[(i + 1) % n]; a += x0 * y1 - x1 * y0; }
  return a / 2;
}
export function inside(p, x, y) {
  let hit = false;
  for (let i = 0, j = p.length - 1; i < p.length; j = i++) if ((p[i][1] > y) !== (p[j][1] > y) && x < (p[j][0] - p[i][0]) * (y - p[i][1]) / (p[j][1] - p[i][1]) + p[i][0]) hit = !hit;
  return hit;
}
// Height when the map has none: 6 to 18 m, larger footprints higher, the same every time.
export const guessHeight = (size, seed) => 6 + 12 * Math.min(1, Math.sqrt(size) / 42) * (0.55 + 0.45 * hash(seed));

// Outlines as drawn: off the asphalt where they stick out over it, on legs where they stand across it.
// `depth(x, y)` is metres to the kerb, negative on the road. Returns {pts, h, y0, seed}, or null.
export function fit(building, depth, radius) {
  let p = [];
  for (let i = 0; i < building.pts.length; i += 2) p.push([building.pts[i], building.pts[i + 1]]);
  p = p.filter((q, i) => Math.hypot(q[0] - p[(i + 1) % p.length][0], q[1] - p[(i + 1) % p.length][1]) > 0.05);
  if (p.length < 3) return null;
  const size = area(p);
  if (Math.abs(size) < 6) return null;
  if (size < 0) p.reverse();
  const cx = p.reduce((n, q) => n + q[0], 0) / p.length, cy = p.reduce((n, q) => n + q[1], 0) / p.length;
  if (Math.hypot(cx, cy) > radius + 12) return null;
  const seed = Math.abs(Math.round(cx * 7) * 31 + Math.round(cy * 7)), h = building.h ?? guessHeight(Math.abs(size), seed);
  const push = ([x, y]) => {
    for (let k = 0; k < 6; k++) {
      const f = depth(x, y);
      if (f >= KEEP || f > 900) break;
      const gx = depth(x + 0.8, y) - depth(x - 0.8, y), gy = depth(x, y + 0.8) - depth(x, y - 0.8), l = Math.hypot(gx, gy);
      if (l < 0.05 || l > 100) break;
      const step = Math.min(1.6, KEEP - f + 0.05);
      x += gx / l * step; y += gy / l * step;
    }
    return [x, y];
  };
  const out = [];
  let moved = false;
  p.forEach((a, i) => {
    const b = p[(i + 1) % p.length], n = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / 3)), row = [];
    for (let k = 0; k < n; k++) row.push([a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n]);
    if (row.every((q) => depth(...q) >= KEEP)) { out.push(a); return; }
    moved = true;
    out.push(...row.map(push));
  });
  p = out;
  if (moved && area(p) < 6) return null;
  let on = 0;
  if (moved || Math.abs(size) > 30) {
    const xs = p.map((q) => q[0]), ys = p.map((q) => q[1]);
    for (let x = Math.min(...xs); x <= Math.max(...xs) && !on; x += 2.5) for (let y = Math.min(...ys); y <= Math.max(...ys); y += 2.5) if (depth(x, y) < 0.1 && inside(p, x, y)) { on = 1; break; }
  }
  if (on || p.some((q) => depth(...q) < 0.1)) return h > UNDER + 5 ? { pts: p, h, y0: UNDER, seed } : null;
  return { pts: p, h, y0: 0, seed };
}

// All buildings in one geometry. aWall: metres along the wall, height, length of the wall; aLook: seed, glass, height of the foot, kind.
export function buildingGeometry(list) {
  const pos = [], nor = [], col = [], wall = [], look = [], c = new THREE.Color();
  const tri = (a, b, d, n, wa, wb, wd, k) => { pos.push(...a, ...b, ...d); nor.push(...n, ...n, ...n); wall.push(...wa, ...wb, ...wd); for (let i = 0; i < 3; i++) { col.push(c.r, c.g, c.b); look.push(...k); } };
  const quad = (a, b, d, e, n, w, k) => { tri(a, b, d, n, w[0], w[1], w[2], k); tri(a, d, e, n, w[0], w[2], w[3], k); };
  for (const o of list) {
    const { pts: p, seed } = o, y0 = o.y0 || KERB - 0.05, top = Math.max(o.h, y0 + 3), glassy = o.h > 32 && hash(seed + 5) < 0.6 ? 1 : 0;
    c.set(glassy ? 0x8b969c : WALLS[Math.floor(hash(seed + 1) * WALLS.length)]);
    const k = [hash(seed + 2), glassy, o.y0, 0], trim = [k[0], 0, 0, 1], n = p.length;
    for (let i = 0; i < n; i++) {
      const [ax, ay] = p[i], [bx, by] = p[(i + 1) % n], l = Math.hypot(bx - ax, by - ay) || 1, ex = (by - ay) / l, ey = -(bx - ax) / l;    // outward
      const at = (x, y, z) => [x, z, -y], N = [ex, 0, -ey];
      quad(at(ax, ay, y0), at(bx, by, y0), at(bx, by, top), at(ax, ay, top), N, [[0, 0, l], [l, 0, l], [l, top - y0, l], [0, top - y0, l]], k);
      // A ledge round the roof, a little proud of the wall.
      const t = 0.22, up = top + 0.55, lo = top - 0.12, w = [[0, 0, l], [l, 0, l], [l, 1, l], [0, 1, l]];
      const A = [ax + ex * t, ay + ey * t], B = [bx + ex * t, by + ey * t], C = [ax - ex * 0.16, ay - ey * 0.16], D = [bx - ex * 0.16, by - ey * 0.16];
      quad(at(...A, lo), at(...B, lo), at(...B, up), at(...A, up), N, w, trim);
      quad(at(...A, up), at(...B, up), at(...D, up), at(...C, up), [0, 1, 0], w, trim);
      quad(at(...D, top), at(...C, top), at(...C, up), at(...D, up), [-ex, 0, ey], w, trim);
      if (o.y0) quad(at(...B, lo), at(...A, lo), at(ax, ay, lo), at(bx, by, lo), [0, -1, 0], w, trim);
    }
    const flat = p.map(([x, y]) => new THREE.Vector2(x, y));
    for (const [i, j, m] of THREE.ShapeUtils.triangulateShape(flat, [])) {
      const v = [i, j, m].map((q) => [p[q][0], top, -p[q][1]]), w = v.map((q) => [q[0], q[1], q[2]]), a = (p[j][0] - p[i][0]) * (p[m][1] - p[i][1]) - (p[j][1] - p[i][1]) * (p[m][0] - p[i][0]);
      const [q0, q1, q2] = a > 0 ? [0, 1, 2] : [0, 2, 1];
      tri(v[q0], v[q1], v[q2], [0, 1, 0], w[q0], w[q1], w[q2], k);
      if (o.y0) { const u = v.map(([x, , z]) => [x, y0, z]); tri(u[q0], u[q2], u[q1], [0, -1, 0], w[0], w[0], w[0], trim); }
    }
  }
  const g = new THREE.BufferGeometry();
  for (const [name, list_] of [['position', pos], ['normal', nor], ['color', col], ['aWall', wall]]) g.setAttribute(name, new THREE.Float32BufferAttribute(list_, 3));
  g.setAttribute('aLook', new THREE.Float32BufferAttribute(look, 4));
  return g;
}

// Parks in green, water in blue, roofs in red: read by the ground's shader and
// by whoever wants to know whether a tree can stand somewhere.
export class Plan {
  constructor(place, buildings, size = 1024) {
    this.half = place.radius + MARGIN;
    this.size = size;
    this.canvas = Object.assign(document.createElement('canvas'), { width: size, height: size });
    const g = this.canvas.getContext('2d', { willReadFrequently: true }), k = size / (2 * this.half);
    g.fillStyle = '#000';
    g.fillRect(0, 0, size, size);
    g.globalCompositeOperation = 'lighter';
    const draw = (pts, colour) => {
      g.fillStyle = colour;
      g.beginPath();
      pts.forEach(([x, y], i) => g[i ? 'lineTo' : 'moveTo']((x + this.half) * k, (this.half - y) * k));
      g.closePath();
      g.fill();
    };
    const pairs = (flat) => Array.from({ length: flat.length / 2 }, (_, i) => [flat[2 * i], flat[2 * i + 1]]);
    this.areas = (place.areas ?? []).map((a) => ({ kind: a.kind, pts: pairs(a.pts) }));
    for (const a of this.areas) draw(a.pts, a.kind === 'water' ? '#00f' : '#0f0');
    for (const b of buildings) draw(b.pts, '#f00');
    this.data = g.getImageData(0, 0, size, size).data;
    this.texture = new THREE.CanvasTexture(this.canvas);
  }
  // [roof, green, water], each true or false.
  at(x, y) {
    const i = Math.floor((x + this.half) / (2 * this.half) * this.size), j = Math.floor((this.half - y) / (2 * this.half) * this.size);
    if (i < 0 || j < 0 || i >= this.size || j >= this.size) return [false, false, false];
    const q = (j * this.size + i) * 4;
    return [this.data[q] > 100, this.data[q + 1] > 100, this.data[q + 2] > 100];
  }
}

const SPACING = { wood: 55, park: 130, grass: 420 };    // m2 of ground for each tree
export function plantTrees(plan, depth, rnd, radius, most = 750) {
  const trees = [];
  for (const a of plan.areas) {
    if (!SPACING[a.kind]) continue;
    const xs = a.pts.map((p) => p[0]), ys = a.pts.map((p) => p[1]), x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
    const n = Math.min(4000, (x1 - x0) * (y1 - y0) / SPACING[a.kind]);
    for (let k = 0; k < n; k++) {
      const x = x0 + rnd() * (x1 - x0), y = y0 + rnd() * (y1 - y0);
      if (Math.hypot(x, y) > radius - 3 || !inside(a.pts, x, y) || depth(x, y) < 2.4) continue;
      const [roof, , water] = plan.at(x, y);
      if (!roof && !water) trees.push({ x, y, z: KERB, yaw: rnd() * 6, size: 0.8 + rnd() * 0.8 });
    }
  }
  // Too many for a small computer: thin them out evenly.
  return trees.length <= most ? trees : trees.filter((_, i) => i * most % trees.length < most);
}

// Shelters stand at the kerb nearest to the mapped stop, open towards the road.
export function placeShelters(map, plan, depth, controls) {
  const out = [];
  for (const c of controls ?? []) {
    if (c.kind !== 'bus_stop') continue;
    let best = null;
    for (const r of map.built) {
      const q = r.project(c.x, c.y);
      if (q.off > 0.3 || q.s < 12 || q.s > r.e.len - 12) continue;
      const far = Math.abs(q.d) - r.half;
      if (far < 14 && (!best || far < best.far)) best = { r, q, far };
    }
    if (!best) continue;
    const { r, q } = best, p = r.at(q.s, Math.sign(q.d || 1) * (r.half + 1.75)), rightward = q.d * r.side > 0;
    if (depth(p.x, p.y) < 1 || plan.at(p.x, p.y)[0] || out.some((o) => Math.hypot(o.x - p.x, o.y - p.y) < 14)) continue;
    out.push({ ...p, z: KERB, yaw: p.yaw + (rightward ? 0 : Math.PI) });
  }
  return out;
}
