// Road geometry on the page: positions along ribbons, which road is under a
// point, and the signed distance to the nearest kerb from which all surfaces are
// cut. World axes as in the simulation: x east, y north, z up; d is metres to
// the right of the driving direction, or to the left where the map says traffic
// keeps left (`side` -1). No three.js in here, so node can test it.

export const FLOW = { open: 0, emptying: 1, shut: 2 };

export class Ribbon {
  constructor(e, side = 1) {
    this.e = e;
    this.side = side;
    this.n = e.pts.length / 4;
    this.step = e.len / (this.n - 1);
    this.half = e.width / 2;
  }

  // Position and direction at (s, d); straight on beyond either end.
  at(s, d = 0) {
    const { pts, len } = this.e;
    const k = Math.min(Math.max(s, 0), len) / this.step, i = Math.min(Math.floor(k), this.n - 2), t = k - i, a = i * 4, b = a + 4;
    const turn = pts[b + 3] - pts[a + 3];
    const yaw = pts[a + 3] + (turn - 2 * Math.PI * Math.round(turn / (2 * Math.PI))) * t;
    const over = s < 0 ? s : s > len ? s - len : 0, c = Math.cos(yaw), q = Math.sin(yaw);
    d *= this.side;
    return {
      x: pts[a] + (pts[b] - pts[a]) * t + c * over + q * d,
      y: pts[a + 1] + (pts[b + 1] - pts[a + 1]) * t + q * over - c * d,
      z: pts[a + 2] + (pts[b + 2] - pts[a + 2]) * t, yaw,
    };
  }

  // Nearest point on the spine: {s, d, off}, `off` being how far past an end.
  project(x, y) {
    const { pts, len } = this.e;
    let best = Infinity, s = 0, d = 0, off = 0;
    for (let i = 0; i + 1 < this.n; i++) {
      const a = i * 4, ux = pts[a + 4] - pts[a], uy = pts[a + 5] - pts[a + 1], l = Math.hypot(ux, uy) || 1e-9;
      const px = x - pts[a], py = y - pts[a + 1];
      const raw = (px * ux + py * uy) / l, t = Math.min(l, Math.max(0, raw));
      const qx = px - ux / l * t, qy = py - uy / l * t, dist = qx * qx + qy * qy;
      if (dist < best) {
        best = dist;
        s = (i + t / l) * this.step;
        d = (px * uy - py * ux) / l;
        off = i === 0 && raw < 0 ? -raw : i === this.n - 2 && raw > l ? raw - l : 0;
      }
    }
    return { s: Math.min(len, s), d: d * this.side, off };
  }

  // Drivable interval of d, without bus bays (as in the simulation).
  bounds(s) {
    const l = this.e.limits;
    if (!l?.length) return [-this.half, this.half];
    if (s <= l[0][0]) return [l[0][1], l[0][2]];
    for (let i = 1; i < l.length; i++) {
      if (s > l[i][0]) continue;
      const t = (s - l[i - 1][0]) / Math.max(1e-9, l[i][0] - l[i - 1][0]);
      return [l[i - 1][1] + (l[i][1] - l[i - 1][1]) * t, l[i - 1][2] + (l[i][2] - l[i - 1][2]) * t];
    }
    return [l.at(-1)[1], l.at(-1)[2]];
  }
}

const smooth = (a, b, x) => { const t = Math.min(1, Math.max(0, (x - a) / (b - a))); return t * t * (3 - 2 * t); };

export class RoadMap {
  constructor(world) {
    this.world = world;
    this.real = !!world.place;
    this.side = world.mirror ? -1 : 1;
    this.ribbons = [];
    this.turned = new Map();                   // street -> the ribbon that runs the other way on the same asphalt
    this.bans = new Set();
    this.add(world.edges);
    this.built = this.ribbons.filter((r) => !r.e.connector && r.e.reverses === undefined);
    this.bays = new Map();
    for (const b of world.busStops) this.bays.set(b.edge, [...(this.bays.get(b.edge) ?? []), b]);
    this.findMedians();
    this.choose();
  }
  add(edges) {
    for (const e of edges) {
      const r = new Ribbon(e, this.side);
      this.ribbons[e.id] = r;
      this.world.edges[e.id] = e;
      if (e.reverses !== undefined) this.turned.set(e.reverses, r);
    }
  }

  // Of two ribbons on the same asphalt, the one that is in use.
  choose() {
    this.streets = this.built.map((r) => {
      const t = this.turned.get(r.e.id);
      return t && r.e.flow && (t.e.flow !== FLOW.shut || t.e.wanted) ? t : r;
    });
  }

  // What the player changed about the roads. True when the paint has to be redone.
  apply(m) {
    const { edges } = this.world;
    this.add(m.edges);
    const key = JSON.stringify([m.state, m.limits, m.bans, m.junctions.map((j) => j.signal)]);
    if (key === this.key) return false;
    this.key = key;
    for (const [id, flow, kmh, yields, stop] of m.state) Object.assign(edges[id], { flow, speed: kmh / 3.6, yields, stop });
    for (const r of this.ribbons) if (!r.e.connector) r.e.limits = m.limits[r.e.id] ?? [];
    this.bans = new Set(m.bans);
    this.changes = new Map(m.streets.map((q) => [q.id, q]));
    this.world.junctions = m.junctions;
    this.world.signals = m.signals;
    for (const e of edges) if (e.connector) e.group = -1;
    for (let i = 0; i < m.groups.length; i += 2) edges[m.groups[i]].group = m.groups[i + 1];
    this.choose();
    return true;
  }

  // Where roads enter and leave: {x, y, yaw} with yaw pointing out.
  get ends() {
    if (this.ends_) return this.ends_;
    const out = [];
    for (const r of this.built) {
      if (r.e.start < 0) { const p = r.at(0); out.push({ x: p.x, y: p.y, yaw: p.yaw + Math.PI, r }); }
      if (r.e.end < 0) out.push({ ...r.at(r.e.len), r });
    }
    return this.ends_ = out;
  }

  // The same street under one number, whichever way or side of it was clicked.
  streetOf(id) {
    const e = this.world.edges[id], own = e.reverses ?? id, twin = this.world.edges[own].twin ?? -1;
    return twin >= 0 ? Math.min(own, twin) : own;
  }

  // The carriageway on the left of this one: {other, gap, facing}.
  beside(r) {
    const g = this.gap.get(r.e.reverses ?? r.e.id);
    if (!g) return null;
    const other = this.streets.find((o) => (o.e.reverses ?? o.e.id) === g.other);
    return { other, gap: g.gap, facing: (other.e.reverses !== undefined) === (r.e.reverses !== undefined) };
  }

  // For each street: the carriageway going the other way and the gap between them.
  findMedians() {
    this.gap = new Map();
    for (const r of this.built) {
      const m = r.at(r.e.len / 2);
      let best = null;
      for (const o of this.built) {
        if (o === r) continue;
        const q = o.project(m.x, m.y), t = o.at(q.s);
        const facing = Math.cos(t.yaw - m.yaw);
        if (q.off > 0.5 || facing > -0.9 || q.d > 0) continue;
        const gap = -q.d - o.half - r.half;
        if (gap > -0.1 && gap < 9 && (!best || gap < best.gap)) best = { gap, other: o.e.id };
      }
      if (best) this.gap.set(r.e.id, best);
    }
  }

  // Street under a point, or null.
  locate(x, y) {
    let best = null, close = Infinity;
    for (const r of this.streets) {
      const q = r.project(x, y);
      if (q.off > 0.3) continue;
      const [lo, hi] = r.bounds(q.s);
      if (q.d < lo - 0.2 || q.d > hi + 0.2 || Math.abs(q.d) >= close) continue;
      close = Math.abs(q.d);
      best = { edge: r.e.id, s: q.s, d: q.d };
    }
    return best;
  }

  // Right-hand edge of the asphalt at s, bus bay included.
  right(r, s) {
    let extra = 0;
    for (const b of this.bays.get(r.e.id) ?? []) extra = Math.max(extra, b.bayWidth * smooth(b.bay0 - 9, b.bay0 + 1, s) * smooth(b.bay1 + 9, b.bay1 - 1, s));
    return r.half + extra;
  }
  // Left-hand edge; a slit between two carriageways is paint, not a kerb.
  left(r) {
    const g = this.gap.get(r.e.id)?.gap;
    return r.half + (g !== undefined && g < 1.2 ? g / 2 + 0.06 : 0);
  }

  // Outline of a crossing: straight across each arm, rounded at the corners.
  outline(j) {
    if (this.real) return this.outlineAny(j);
    const centre = [j.x, j.y];
    const arms = j.exits.map((id) => {
      const out = this.ribbons[id], a = out.at(0);
      // The approach on the same arm is the one that ends next to where this exit begins.
      let inn = null, near = Infinity;
      for (const k of j.approaches) {
        const r = this.ribbons[k], p = r.at(r.e.len), g = Math.hypot(p.x - a.x, p.y - a.y);
        if (g < near) { near = g; inn = r; }
      }
      return { out, inn, angle: Math.atan2(a.y - centre[1], a.x - centre[0]) };
    }).sort((p, q) => p.angle - q.angle);
    const pts = [];
    arms.forEach((arm, k) => {
      const next = arms[(k + 1) % arms.length];
      const p0 = arm.out.at(0.4, arm.out.half), p1 = arm.inn.at(arm.inn.e.len - 0.4, arm.inn.half), p2 = next.out.at(0.4, next.out.half);
      pts.push([p0.x, p0.y], [p1.x, p1.y]);
      const c = Math.cos(p1.yaw), s = Math.sin(p1.yaw), c2 = Math.cos(p2.yaw), s2 = Math.sin(p2.yaw);
      const det = c * s2 - s * c2;
      if (Math.abs(det) < 0.2) return;           // opposite arms with nothing between: a straight kerb
      const t = ((p2.x - p1.x) * s2 - (p2.y - p1.y) * c2) / det;
      const ax = p1.x + c * t, ay = p1.y + s * t;
      for (let i = 1; i < 12; i++) {
        const u = i / 12, v = 1 - u;
        pts.push([v * v * p1.x + 2 * u * v * ax + u * u * p2.x, v * v * p1.y + 2 * u * v * ay + u * u * p2.y]);
      }
    });
    return pts;
  }

  // The same for any mix of one-way and two-way streets at any angle.
  outlineAny(j) {
    const ends = [];
    for (const [list, out] of [[j.exits, 1], [j.approaches, -1]]) for (const id of list) {
      const r = this.ribbons[id];
      if (r.e.reverses !== undefined) continue;
      const s = out > 0 ? 0.3 : r.e.len - 0.3, p = r.at(s), h = r.half;
      const ux = Math.cos(p.yaw) * out, uy = Math.sin(p.yaw) * out;               // away from the junction
      ends.push({ x: p.x, y: p.y, ux, uy, lo: -h, hi: h, angle: 0 });
    }
    // Two directions of one street are one arm. `lo` and `hi` are metres to the left of its axis.
    const arms = [];
    for (const e of ends) {
      const a = arms.find((q) => q.ux * e.ux + q.uy * e.uy > 0.94 && Math.abs((e.x - q.x) * q.ux + (e.y - q.y) * q.uy) < 6 && Math.abs((e.y - q.y) * q.ux - (e.x - q.x) * q.uy) < q.hi - q.lo + e.hi + 1.5);
      if (!a) { arms.push({ ...e }); continue; }
      const off = (e.y - a.y) * a.ux - (e.x - a.x) * a.uy;
      a.lo = Math.min(a.lo, off + e.lo); a.hi = Math.max(a.hi, off + e.hi);
    }
    if (!arms.length) return [];
    const cx = arms.reduce((n, a) => n + a.x, 0) / arms.length, cy = arms.reduce((n, a) => n + a.y, 0) / arms.length;
    for (const a of arms) { const m = (a.lo + a.hi) / 2; a.angle = Math.atan2(a.y + a.ux * m - cy, a.x - a.uy * m - cx); }
    arms.sort((p, q) => p.angle - q.angle);
    const corner = (a, k) => ({ x: a.x - a.uy * k, y: a.y + a.ux * k, ux: a.ux, uy: a.uy }), pts = [];
    arms.forEach((a, k) => {
      const b = arms[(k + 1) % arms.length], p1 = corner(a, a.hi), p2 = corner(b, b.lo);
      pts.push([a.x - a.uy * a.lo, a.y + a.ux * a.lo], [p1.x, p1.y]);
      if (a === b) return;
      const det = p1.ux * p2.uy - p1.uy * p2.ux;
      if (Math.abs(det) < 0.17) return;
      // Where the two kerbs would meet; a rounded corner when that is towards the middle.
      const t = ((p2.x - p1.x) * p2.uy - (p2.y - p1.y) * p2.ux) / det, u = ((p2.x - p1.x) * p1.uy - (p2.y - p1.y) * p1.ux) / det;
      if (t > -0.2 || u > -0.2 || t < -45 || u < -45) return;
      const ax = p1.x + p1.ux * t, ay = p1.y + p1.uy * t;
      for (let i = 1; i < 8; i++) { const w = i / 8, v = 1 - w; pts.push([v * v * p1.x + 2 * w * v * ax + w * w * p2.x, v * v * p1.y + 2 * w * v * ay + w * w * p2.y]); }
    });
    return pts;
  }

  // Metres to the kerb on a grid: negative on asphalt. `side` tells which side of
  // the nearest road a point is on: +1 the pavement, -1 the median or island.
  distanceField(margin = 45, cell = 1, reach = 26) {
    const [x0, y0, x1, y1] = this.world.bounds;
    const ox = Math.floor(x0 - margin), oy = Math.floor(y0 - margin);
    const nx = Math.ceil((x1 + margin - ox) / cell) + 1, ny = Math.ceil((y1 + margin - oy) / cell) + 1;
    const f = new Float32Array(nx * ny).fill(999), z = new Float32Array(nx * ny), side = new Int8Array(nx * ny).fill(1);
    const cells = (ax, ay, bx, by, pad, visit) => {
      const i0 = Math.max(0, Math.floor((Math.min(ax, bx) - pad - ox) / cell)), i1 = Math.min(nx - 1, Math.ceil((Math.max(ax, bx) + pad - ox) / cell));
      const j0 = Math.max(0, Math.floor((Math.min(ay, by) - pad - oy) / cell)), j1 = Math.min(ny - 1, Math.ceil((Math.max(ay, by) + pad - oy) / cell));
      for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) visit(j * nx + i, ox + i * cell, oy + j * cell);
    };
    const put = (k, value, height, which) => { if (value < f[k]) { f[k] = value; z[k] = height; side[k] = which; } };

    const beds = this.ribbons.filter((r) => r.e.reverses === undefined);
    // A road that was cut short of the circle is drawn on to its edge.
    if (this.real) for (const { x, y, yaw, r } of this.ends) {
      const far = this.world.place.radius + 4 - Math.hypot(x, y);
      if (far > 1) beds.push(new Ribbon({ connector: true, len: far, width: r.e.width, pts: [x, y, 0, yaw, x + Math.cos(yaw) * far, y + Math.sin(yaw) * far, 0, yaw] }, this.side));
    }
    for (const r of beds) {
      const { pts } = r.e, left = this.left(r), last = r.n - 2;
      for (let i = 0, j; i <= last; i = j + 1) {
        // Straight pieces go together, up to a length at which their box is still small.
        for (j = i; j < last && (j + 2 - i) * r.step < 13 && Math.abs(pts[j * 4 + 11] - pts[i * 4 + 3]) < 0.004 && pts[j * 4 + 10] === pts[i * 4 + 2]; ++j);
        const a = i * 4, b = j * 4 + 4, ax = pts[a], ay = pts[a + 1], ux = pts[b] - ax, uy = pts[b + 1] - ay, l = Math.hypot(ux, uy) || 1e-9;
        const cx = ux / l, cy = uy / l, s0 = i * r.step;
        cells(ax, ay, pts[b], pts[b + 1], r.half + (this.real && r.e.connector ? Math.min(5, reach) : reach), (k, x, y) => {
          const t = (x - ax) * cx + (y - ay) * cy, d = ((x - ax) * cy - (y - ay) * cx) * this.side;
          let over = t < 0 ? -t : t > l ? t - l : 0;
          // Between two pieces of a bend there is no end to walk round.
          if (over > 0 && over < 0.8 && ((t < 0 && i > 0) || (t > l && j < last))) over = 0;
          const edge = d > 0 ? d - (over ? r.half : this.right(r, s0 + t)) : -d - left;
          const value = over > 0 ? Math.hypot(over, Math.max(0, edge)) : edge;
          const w = Math.min(1, Math.max(0, t / l));
          put(k, value, pts[a + 2] + (pts[b + 2] - pts[a + 2]) * w, d > 0 ? 1 : -1);
        });
      }
    }
    for (const j of this.world.junctions) {
      if (j.roundabout) continue;
      const poly = this.outline(j);
      if (poly.length < 3) continue;
      const xs = poly.map((p) => p[0]), ys = poly.map((p) => p[1]);
      cells(Math.min(...xs), Math.min(...ys), Math.max(...xs), Math.max(...ys), 12, (k, x, y) => {
        let best = Infinity, inside = false;
        for (let i = 0, q = poly.length - 1; i < poly.length; q = i++) {
          const [ax, ay] = poly[q], [bx, by] = poly[i];
          const ux = bx - ax, uy = by - ay, t = Math.min(1, Math.max(0, ((x - ax) * ux + (y - ay) * uy) / (ux * ux + uy * uy || 1e-9)));
          best = Math.min(best, Math.hypot(x - ax - ux * t, y - ay - uy * t));
          if ((ay > y) !== (by > y) && x < ((bx - ax) * (y - ay)) / (by - ay) + ax) inside = !inside;
        }
        put(k, inside ? -best : best, 0, 1);
      });
    }
    // An island is planted right up to its tip, even where the nearest road is the
    // one that passes in front of it.
    let edge = [];
    for (let k = 0; k < f.length; k++) if (side[k] < 0 && f[k] > 0 && f[k] < 40) edge.push(k);
    for (let n = 0; n < 14 / cell; n++) {
      const next = [];
      for (const k of edge) for (const q of [k - 1, k + 1, k - nx, k + nx]) if (f[q] > 0 && f[q] < 5 && side[q] > 0) { side[q] = -1; next.push(q); }
      edge = next;
    }
    return new Field({ ox, oy, nx, ny, cell, f, z, side });
  }
}

export class Field {
  constructor(o) { Object.assign(this, o); }

  // Bilinear; 999 outside the grid.
  sample(x, y, a = this.f) {
    const u = (x - this.ox) / this.cell, v = (y - this.oy) / this.cell, i = Math.floor(u), j = Math.floor(v);
    if (i < 0 || j < 0 || i >= this.nx - 1 || j >= this.ny - 1) return a === this.f ? 999 : 0;
    const s = u - i, t = v - j, k = j * this.nx + i;
    return (a[k] * (1 - s) + a[k + 1] * s) * (1 - t) + (a[k + this.nx] * (1 - s) + a[k + this.nx + 1] * s) * t;
  }

  // Cuts the part with lo <= value < hi out of every grid cell. `want(k)` picks
  // cells by index. Calls out(x, y, value, z) for triangle corners.
  // Where the value does not matter to the picture (between `from` and `to`) and
  // the ground is flat, up to 16 by 16 cells become one square.
  band(lo, hi, want, out, from = Infinity, to = Infinity) {
    const { nx, ny, f, z, ox, oy, cell } = this, done = new Uint8Array(nx * ny);
    from = Math.max(from, lo); to = Math.min(to, hi);
    for (const B of from < Infinity ? [16, 8, 4, 2] : []) {
      const flat = (i0, j0) => {
        const first = j0 * nx + i0;
        if (done[first]) return false;
        for (let j = j0; j <= j0 + B; j++) for (let k = j * nx + i0, last = k + B; k <= last; k++) if (f[k] < from || f[k] > to || z[k] !== z[first] || (want && !want(k))) return false;
        return true;
      };
      // Squares of different sizes share edges; a hair of overlap keeps the seams shut.
      const lap = 0.02, rim = (n) => (n ? B * cell + lap : -lap);
      for (let j = 0; j + B < ny; j += B) for (let i = 0; i + B < nx; i += B) {
        if (!flat(i, j)) continue;
        for (let y = j; y < j + B; y++) done.fill(1, y * nx + i, y * nx + i + B);
        const at = (u, v) => { const k = (j + v * B) * nx + i + u * B; out(ox + i * cell + rim(u), oy + j * cell + rim(v), f[k], z[k]); };
        at(0, 0); at(1, 0); at(1, 1); at(0, 0); at(1, 1); at(0, 1);
      }
    }
    const clip = (poly, level, above) => {
      const keep = [];
      for (let i = 0; i < poly.length; i++) {
        const a = poly[i], b = poly[(i + 1) % poly.length], ina = above ? a[2] >= level : a[2] <= level, inb = above ? b[2] >= level : b[2] <= level;
        if (ina) keep.push(a);
        if (ina !== inb) { const t = (level - a[2]) / (b[2] - a[2]); keep.push(a.map((v, n) => v + (b[n] - v) * t)); }
      }
      return keep;
    };
    for (let j = 0; j + 1 < ny; j++) for (let i = 0; i + 1 < nx; i++) {
      const k = j * nx + i, ks = [k, k + 1, k + nx + 1, k + nx];
      if (done[k]) continue;
      const vs = ks.map((q) => f[q]), top = Math.max(...vs), low = Math.min(...vs);
      if (top < lo || low > hi || (want && !want(k))) continue;
      const x = ox + i * cell, y = oy + j * cell;
      const c = [[x, y, vs[0], z[ks[0]]], [x + cell, y, vs[1], z[ks[1]]], [x + cell, y + cell, vs[2], z[ks[2]]], [x, y + cell, vs[3], z[ks[3]]]];
      const whole = low >= lo && top <= hi;
      for (const tri of [[c[0], c[1], c[2]], [c[0], c[2], c[3]]]) {
        let p = tri;
        if (!whole) p = clip(clip(p, lo, true), hi, false);
        for (let n = 1; n + 1 < p.length; n++) { out(...p[0]); out(...p[n]); out(...p[n + 1]); }
      }
    }
  }

  // Line segments where the value crosses `level`, higher ground on the left.
  contour(level, out) {
    const { nx, ny, f, z, ox, oy, cell } = this;
    for (let j = 0; j + 1 < ny; j++) for (let i = 0; i + 1 < nx; i++) {
      const k = j * nx + i, x = ox + i * cell, y = oy + j * cell;
      const c = [[x, y, f[k], z[k]], [x + cell, y, f[k + 1], z[k + 1]], [x + cell, y + cell, f[k + nx + 1], z[k + nx + 1]], [x, y + cell, f[k + nx], z[k + nx]]];
      for (const tri of [[c[0], c[1], c[2]], [c[0], c[2], c[3]]]) {
        const hit = [];
        for (let e = 0; e < 3; e++) {
          const a = tri[e], b = tri[(e + 1) % 3];
          if ((a[2] >= level) === (b[2] >= level)) continue;
          const t = (level - a[2]) / (b[2] - a[2]);
          hit.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[3] + (b[3] - a[3]) * t, a[2] >= level]);
        }
        // Walking round counter-clockwise, leaving high ground means the high part is on the left of exit -> entry.
        if (hit.length === 2) { const [p, q] = hit[0][3] ? [hit[1], hit[0]] : [hit[0], hit[1]]; out(q, p); }
      }
    }
  }
}
