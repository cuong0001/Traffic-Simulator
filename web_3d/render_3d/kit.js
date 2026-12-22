// Small modelling kit: shapes that are merged into one geometry per object, with
// what the shader needs to know stored per vertex.
import * as THREE from '../vendor/three/three.module.js';

// What a surface does. `aMat` = roughness, metalness, share of the instance paint, lamp channel.
export const LAMP = { none: 0, head: 1, tail: 2, left: 3, right: 4, red: 5, blue: 6, always: 7 };
export const SURFACE = {
  paint: { color: 0xffffff, rough: 0.32, metal: 0.25, paint: 1 },
  glass: { color: 0x0d151c, rough: 0.06, metal: 0.55 },
  rubber: { color: 0x15161a, rough: 0.95, metal: 0 },
  plastic: { color: 0x22252a, rough: 0.7, metal: 0 },
  chrome: { color: 0xc9d0d6, rough: 0.22, metal: 0.95 },
  steel: { color: 0x8d959c, rough: 0.45, metal: 0.7 },
  white: { color: 0xeceeee, rough: 0.5, metal: 0 },
  skin: { color: 0xb98662, rough: 0.8, metal: 0 },
  head: { color: 0xdfe8ee, rough: 0.12, metal: 0.3, lamp: LAMP.head },
  tail: { color: 0x7a0e12, rough: 0.25, metal: 0.1, lamp: LAMP.tail },
  left: { color: 0x9a5208, rough: 0.25, metal: 0.1, lamp: LAMP.left },
  right: { color: 0x9a5208, rough: 0.25, metal: 0.1, lamp: LAMP.right },
};

export class Builder {
  constructor() { this.parts = []; }

  // wheel: {x, y, z, steer} turns the part about an axle through that point.
  add(geometry, surface, { wheel, color } = {}) {
    const s = typeof surface === 'string' ? SURFACE[surface] : surface;
    const g = geometry.index ? geometry.toNonIndexed() : geometry;
    this.parts.push({ g, s, wheel, color: new THREE.Color(color ?? s.color) });
    return this;
  }

  // The same thing on the other side (z mirrored).
  both(geometry, surface, opts = {}) {
    this.add(geometry, surface, opts);
    const m = geometry.clone().scale(1, 1, -1);
    const g = m.index ? m.toNonIndexed() : m;
    flipWinding(g);
    const swap = { left: 'right', right: 'left' };
    const w = opts.wheel && { ...opts.wheel, z: -opts.wheel.z };
    return this.add(g, swap[surface] ?? surface, { ...opts, wheel: w });
  }

  build() {
    const total = this.parts.reduce((n, p) => n + p.g.attributes.position.count, 0);
    const pos = new Float32Array(total * 3), nor = new Float32Array(total * 3), col = new Float32Array(total * 3);
    const mat = new Float32Array(total * 4), whl = new Float32Array(total * 4);
    let at = 0;
    for (const { g, s, wheel, color } of this.parts) {
      const n = g.attributes.position.count;
      pos.set(g.attributes.position.array.subarray(0, n * 3), at * 3);
      nor.set(g.attributes.normal.array.subarray(0, n * 3), at * 3);
      for (let i = at; i < at + n; i++) {
        col.set([color.r, color.g, color.b], i * 3);
        mat.set([s.rough, s.metal, s.paint ?? 0, s.lamp ?? 0], i * 4);
        if (wheel) whl.set([wheel.x, wheel.y, wheel.z, wheel.steer ?? 1], i * 4);
      }
      at += n;
    }
    const out = new THREE.BufferGeometry();
    out.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    out.setAttribute('normal', new THREE.BufferAttribute(nor, 3));
    out.setAttribute('color', new THREE.BufferAttribute(col, 3));
    out.setAttribute('aMat', new THREE.BufferAttribute(mat, 4));
    out.setAttribute('aWheel', new THREE.BufferAttribute(whl, 4));
    out.computeBoundingSphere();
    return out;
  }
}

function flipWinding(g) {
  for (const a of Object.values(g.attributes)) {
    const n = a.itemSize, v = a.array;
    for (let t = 0; t < a.count; t += 3)
      for (let k = 0; k < n; k++) { const p = (t + 1) * n + k, q = (t + 2) * n + k; [v[p], v[q]] = [v[q], v[p]]; }
  }
  return g;
}

// A body stretched through cross-sections along x. Each station is
// {x, y0, y1, w0, w1, r}: bottom and top height, half width at bottom and top,
// corner radius. `n` points per corner.
export function loft(stations, n = 3) {
  const ring = ({ x, y0, y1, w0, w1, r }) => {
    const pts = [];
    const corner = (cy, cz, a0) => {
      for (let k = 0; k <= n; k++) {
        const a = a0 + (k / n) * Math.PI / 2;
        pts.push([x, cy + Math.sin(a) * r, cz + Math.cos(a) * r]);
      }
    };
    const rr = Math.min(r, (y1 - y0) / 2, w0, w1);
    r = rr;
    corner(y1 - r, w1 - r, 0);
    corner(y1 - r, -w1 + r, Math.PI / 2);
    corner(y0 + r, -w0 + r, Math.PI);
    corner(y0 + r, w0 - r, Math.PI * 1.5);
    return pts;
  };
  const rings = stations.map(ring), m = rings[0].length;
  const pos = [], idx = [];
  for (const r of rings) for (const p of r) pos.push(...p);
  for (let i = 0; i + 1 < rings.length; i++)
    for (let k = 0; k < m; k++) {
      const a = i * m + k, b = i * m + (k + 1) % m, c = a + m, d = b + m;
      idx.push(a, c, b, b, c, d);
    }
  // Ends get their own vertices so the edge stays crisp.
  const cap = (i, flip) => {
    const base = pos.length / 3;
    for (const p of rings[i]) pos.push(...p);
    for (let k = 1; k + 1 < m; k++) idx.push(...(flip ? [base, base + k + 1, base + k] : [base, base + k, base + k + 1]));
  };
  cap(0, false);
  cap(rings.length - 1, true);
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setIndex(idx);
  g.computeVertexNormals();
  // Forward is +x and rings run counter-clockwise seen from the front, so check once and fix.
  const p = g.attributes.position, nrm = g.attributes.normal;
  let out = 0;
  const c = new THREE.Vector3();
  g.computeBoundingBox();
  g.boundingBox.getCenter(c);
  for (let i = 0; i < p.count; i++) out += (p.getY(i) - c.y) * nrm.getY(i) + (p.getZ(i) - c.z) * nrm.getZ(i) + (p.getX(i) - c.x) * nrm.getX(i);
  if (out < 0) {
    for (let i = 0; i < idx.length; i += 3) [idx[i + 1], idx[i + 2]] = [idx[i + 2], idx[i + 1]];
    g.setIndex(idx);
    g.computeVertexNormals();
  }
  return g;
}

export const box = (l, h, w, x = 0, y = 0, z = 0) => new THREE.BoxGeometry(l, h, w).translate(x, y, z);

// A box with softened edges.
export const slab = (l, h, w, x = 0, y = 0, z = 0, r = 0.04) =>
  loft([{ x: -l / 2, y0: r, y1: h - r, w0: w / 2 - r, w1: w / 2 - r, r }, { x: -l / 2 + r, y0: 0, y1: h, w0: w / 2, w1: w / 2, r },
    { x: l / 2 - r, y0: 0, y1: h, w0: w / 2, w1: w / 2, r }, { x: l / 2, y0: r, y1: h - r, w0: w / 2 - r, w1: w / 2 - r, r }], 1)
    .translate(x, y - h / 2, z);

export const tube = (a, b, r, seg = 6) => {
  const p = new THREE.Vector3(...a), q = new THREE.Vector3(...b), d = q.clone().sub(p);
  return new THREE.CylinderGeometry(r, r, d.length(), seg, 1)
    .applyQuaternion(new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.normalize()))
    .translate(...p.add(q).multiplyScalar(0.5).toArray());
};

// A wheel with its axle along z, centred on (x, y, z).
export function wheel(b, { x, y, z, r, w, steer = 1, seg = 18, spokes = 5, thin = false }) {
  const at = { x, y, z, steer };
  const side = Math.sign(z) || 1;
  const tyre = new THREE.TorusGeometry(r - w * (thin ? 0.5 : 0.32), w * (thin ? 0.5 : 0.36), thin ? 6 : 7, seg);
  if (!thin) tyre.scale(1, 1, 1.35);
  b.add(tyre.translate(x, y, z), 'rubber', { wheel: at });
  if (thin) {
    b.add(new THREE.CylinderGeometry(0.06, 0.06, 0.1, 8).rotateX(Math.PI / 2).translate(x, y, z), 'steel', { wheel: at });
    for (let k = 0; k < spokes; k++) {
      const a = (k / spokes) * Math.PI * 2;
      b.add(tube([x, y, z], [x + Math.cos(a) * r * 0.82, y + Math.sin(a) * r * 0.82, z], 0.014, 4), 'chrome', { wheel: at });
    }
    return;
  }
  b.add(new THREE.CylinderGeometry(r * 0.66, r * 0.66, w * 0.7, seg).rotateX(Math.PI / 2).translate(x, y, z), 'plastic', { wheel: at });
  for (let k = 0; k < spokes; k++) {
    const g = box(r * 0.6, r * 0.17, w * 0.1, r * 0.34, 0, 0).rotateZ((k / spokes) * Math.PI * 2);
    b.add(g.translate(x, y, z + side * w * 0.38), 'chrome', { wheel: at });
  }
  b.add(new THREE.CylinderGeometry(r * 0.16, r * 0.16, w * 0.12, 8).rotateX(Math.PI / 2).translate(x, y, z + side * w * 0.42), 'steel', { wheel: at });
}
