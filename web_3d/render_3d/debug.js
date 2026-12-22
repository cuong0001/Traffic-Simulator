// F3: what the simulation believes, drawn over what you see.
import * as THREE from '../vendor/three/three.module.js';
import { F, FLAG } from './stream.js';

const BOX = { normal: [0.2, 1, 0.45], alert: [1, 0.15, 0.9], stop: [1, 0.55, 0.1], near: [1, 0.9, 0.15] };
// Colour of a corridor by what it runs into: vehicle, obstacle, signal, yield, crosswalk, bus stop, road edge, merge.
const THREAT = [[0.4, 0.8, 1], [1, 0.75, 0.2], [1, 0.45, 0.15], [1, 0.3, 0.3], [0.95, 0.5, 1], [1, 0.6, 0.8], [0.5, 0.9, 0.9], [0.8, 0.8, 0.8], [0.95, 0.5, 1]];

class Lines {
  constructor(vertices, { width = 1 } = {}) {
    const g = new THREE.BufferGeometry();
    this.p = new Float32Array(vertices * 3);
    this.c = new Float32Array(vertices * 3);
    g.setAttribute('position', new THREE.BufferAttribute(this.p, 3).setUsage(THREE.DynamicDrawUsage));
    g.setAttribute('color', new THREE.BufferAttribute(this.c, 3).setUsage(THREE.DynamicDrawUsage));
    this.mesh = new THREE.LineSegments(g, new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, depthTest: false, toneMapped: false, linewidth: width, fog: false }));
    this.mesh.frustumCulled = false;
    this.mesh.renderOrder = 20;
    this.n = 0;
  }
  begin() { this.n = 0; }
  line(ax, ay, az, bx, by, bz, c) {        // world axes
    if ((this.n + 2) * 3 > this.p.length) return;
    this.p.set([ax, az, -ay, bx, bz, -by], this.n * 3);
    this.c.set([...c, ...c], this.n * 3);
    this.n += 2;
  }
  end() {
    const g = this.mesh.geometry;
    g.setDrawRange(0, this.n);
    g.attributes.position.needsUpdate = g.attributes.color.needsUpdate = true;
  }
}

export class DebugView {
  constructor(classes) {
    this.classes = classes;
    this.group = new THREE.Group();
    this.group.visible = false;
    this.boxes = new Lines(1200 * 32);
    this.paths = new Lines(90000);
    this.grid = new Lines(8000);
    this.beacon = new THREE.Mesh(new THREE.CylinderGeometry(0.5, 0.5, 60, 12, 1, true), new THREE.MeshBasicMaterial({ color: 0xff30d0, transparent: true, opacity: 0.55, depthWrite: false, side: THREE.DoubleSide, toneMapped: false, fog: false }));
    this.beacon.visible = false;
    this.group.add(this.boxes.mesh, this.paths.mesh, this.grid.mesh);
    this.show = { boxes: true, paths: true, vectors: true, grid: false };
    this.data = null;
  }
  set on(v) { this.group.visible = v; if (!v) this.data = null; }
  get on() { return this.group.visible; }

  message(m) {
    this.data = m;
    const { grid } = this;
    grid.begin();
    if (this.show.grid) for (let i = 0; i < m.cells.length; i += 2) {
      const x = m.cells[i], y = m.cells[i + 1], w = m.cell, c = [0.35, 0.55, 0.9], z = 0.12;
      grid.line(x, y, z, x + w, y, z, c); grid.line(x + w, y, z, x + w, y + w, z, c); grid.line(x + w, y + w, z, x, y + w, z, c); grid.line(x, y + w, z, x, y, z, c);
    }
    grid.end();
    const p = this.paths;
    p.begin();
    if (this.show.paths) for (const v of m.list) {
      const c = THREAT[v.threat?.[0] ?? 0], q = v.path;
      for (let i = 0; i + 5 < q.length; i += 3) p.line(q[i], q[i + 1], q[i + 2] + 0.35, q[i + 3], q[i + 4], q[i + 5] + 0.35, c);
      if (!v.threat) continue;
      // Where the two would meet, and a line to it.
      const [, x, y] = v.threat, z = (q[2] ?? 0) + 0.35, r = 0.55;
      p.line(q[0], q[1], z + 0.5, x, y, z + 0.5, c);
      p.line(x - r, y - r, z, x + r, y + r, z, c); p.line(x - r, y + r, z, x + r, y - r, z, c); p.line(x, y, z, x, y, z + 1.6, c);
    }
    p.end();
  }

  update(cars) {
    if (!this.on) return;
    const b = this.boxes, f = cars.f;
    b.begin();
    for (let i = 0; i < cars.count; i++) {
      const o = i * F.n, k = this.classes[cars.cls[i]], flags = cars.flags[i], v = f[o + F.v];
      const c = flags & FLAG.alert ? BOX.alert : flags & (FLAG.stalled | FLAG.crashed | FLAG.stuck) ? BOX.stop : f[o + F.gap] < 1.2 && v > 1 ? BOX.near : BOX.normal;
      const cs = Math.cos(f[o + F.yaw]), sn = Math.sin(f[o + F.yaw]), l = k.length / 2, w = k.width / 2, x = f[o], y = f[o + 1], z = f[o + 2];
      const q = [[l, w], [l, -w], [-l, -w], [-l, w]].map(([a, e]) => [x + cs * a - sn * e, y + sn * a + cs * e]);
      if (this.show.boxes) for (let e = 0; e < 4; e++) {
        const [ax, ay] = q[e], [bx, by] = q[(e + 1) % 4];
        b.line(ax, ay, z + 0.06, bx, by, z + 0.06, c); b.line(ax, ay, z + k.height, bx, by, z + k.height, c); b.line(ax, ay, z + 0.06, ax, ay, z + k.height, c);
      }
      if (this.show.vectors) {
        const h = z + k.height + 0.15;
        if (v > 0.2) b.line(x, y, h, x + cs * v * 0.6, y + sn * v * 0.6, h, [0.3, 0.75, 1]);
        const lat = f[o + F.vlat];
        if (Math.abs(lat) > 0.05) b.line(x, y, h, x + sn * lat * 2, y - cs * lat * 2, h, [1, 0.4, 0.9]);
      }
    }
    b.end();
  }

  flag(p) {                                 // where the watchdog saw an overlap
    this.beacon.visible = !!p;
    if (p) this.beacon.position.set(p.x, 30, -p.y);
  }
}
