// Congestion on the road itself: each 12 m of street is coloured by how fast
// traffic moves there compared with the limit, and shown as strongly as it is busy.
import * as THREE from '../vendor/three/three.module.js';
import { F } from './stream.js';

export function heatColor(k) {                        // 0 standing .. 1 free flow
  k = Math.min(1, Math.max(0, k));
  return k < 0.5 ? [0.85, 0.05 + 1.3 * k, 0.05] : [0.95 - 1.74 * (k - 0.5), 0.7 + 0.1 * (k - 0.5), 0.05 + 0.4 * (k - 0.5)];
}

export class HeatMap {
  constructor(map) {
    this.cells = new Map();
    this.parts = [];                                  // {speed, busy, limit}
    const pos = [];
    for (const r of map.built) {
      const n = Math.max(1, Math.round(r.e.len / 12));
      for (let i = 0; i < n; i++) {
        const s0 = r.e.len * i / n, s1 = r.e.len * (i + 1) / n, k = this.parts.length;
        this.parts.push({ ribbon: r, s0, s1, speed: 1, busy: 0, sum: 0, count: 0 });
        for (let s = s0; s < s1; s += 0.7) for (let d = -r.half; d <= r.half; d += 0.7) { const p = r.at(s, d); this.cells.set(this.key(p.x, p.y), k); }
        for (let m = 0; m < 3; m++) {
          const a = s0 + (s1 - s0) * m / 3, b = s0 + (s1 - s0) * (m + 1) / 3;
          for (const [s, d] of [[a, -r.half], [a, r.half], [b, r.half], [a, -r.half], [b, r.half], [b, -r.half]]) { const p = r.at(s, d); pos.push(p.x, p.z + 0.03, -p.y); }
        }
      }
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
    g.setAttribute('color', new THREE.BufferAttribute(new Float32Array(pos.length / 3 * 4), 4));
    this.mesh = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false, side: THREE.DoubleSide, toneMapped: false, polygonOffset: true, polygonOffsetFactor: -5, polygonOffsetUnits: -5 }));
    this.mesh.visible = false;
    this.mesh.renderOrder = 1;
    this.next = 0;
  }
  key(x, y) { return (Math.round(x) + 5000) * 10007 + Math.round(y) + 5000; }

  update(cars, now) {
    if (now < this.next) return;
    this.next = now + 0.2;
    for (const p of this.parts) p.sum = p.count = 0;
    for (let i = 0; i < cars.count; i++) {
      const o = i * F.n, p = this.parts[this.cells.get(this.key(cars.f[o], cars.f[o + 1]))];
      if (p) { p.sum += cars.f[o + F.v]; p.count++; }
    }
    // The mini-map reads the same numbers, so they are kept up even while this is hidden.
    for (const p of this.parts) {
      p.busy += ((p.count ? 1 : 0) - p.busy) * 0.12;
      if (p.count) p.speed += (p.sum / p.count / (p.ribbon.e.speed * 0.85) - p.speed) * 0.2;
    }
    if (!this.mesh.visible) return;
    const c = this.mesh.geometry.attributes.color;
    this.parts.forEach((p, i) => {
      const [r, g, b] = heatColor(p.speed), a = 0.12 + 0.55 * p.busy;
      for (let k = 0; k < 18; k++) c.setXYZW(i * 18 + k, r, g, b, a);
    });
    c.needsUpdate = true;
  }
}
