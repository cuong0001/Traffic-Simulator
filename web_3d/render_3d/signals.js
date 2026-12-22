// Traffic lights: a gantry over the far side of each approach and a post with a
// countdown at the stop line. Colours come straight from the simulation.
import * as THREE from '../vendor/three/three.module.js';
import { Builder, slab, tube } from './kit.js';
import { propMaterial } from './props.js';
import { KERB } from './surfaces.js';
import { laneTurns } from './surfaces.js';
import { FLOW } from './roadmap.js';

const DARK = { R: 0x2a0505, Y: 0x2a1c03, G: 0x04260f }, LIT = { R: [1, 0.06, 0.04], Y: [1, 0.52, 0.02], G: [0.05, 0.95, 0.36] };
const pole = { color: 0x4a5056, rough: 0.5, metal: 0.6 }, shell = { color: 0x121416, rough: 0.6, metal: 0.1 };

export class Signals {
  constructor(map) {
    this.group = new THREE.Group();
    this.lamps = [];             // {signal, group, color}
    this.posts = [];             // countdown panels
    this.heads = [];             // for picking: {signal, at}
    this.key = Signals.key(map);
    const b = new Builder(), discs = [], arrows = [];
    // Local axes of a head: +x is the way it faces.
    const place = (g, p, yaw, z = 0) => g.rotateY(yaw).translate(p.x, (p.z ?? 0) + z, -p.y);
    const head = (p, yaw, y, signal, group, left) => {
      b.add(place(slab(0.22, 1.16, 0.42, 0, y, 0), p, yaw), shell);
      ['R', 'Y', 'G'].forEach((color, k) => {
        const h = y + 0.34 - k * 0.34;
        b.add(place(new THREE.CylinderGeometry(0.155, 0.155, 0.2, 14, 1, true, 0, Math.PI).rotateZ(-Math.PI / 2).rotateX(-Math.PI / 2 * 0).translate(0.2, h, 0), p, yaw), shell);
        const m = new THREE.Matrix4().makeRotationY(yaw).setPosition(p.x + Math.cos(yaw) * 0.125, h, -(p.y + Math.sin(yaw) * 0.125));
        (left ? arrows : discs).push({ m, i: this.lamps.length });
        this.lamps.push({ signal, group, color });
      });
      this.heads.push({ signal, at: new THREE.Vector3(p.x, y, -p.y) });
    };
    for (const j of map.world.junctions) {
      if (j.signal < 0) continue;
      for (const id of j.approaches) {
        const r = map.ribbons[id];
        if (r.e.flow === FLOW.shut || !r.e.links.length) continue;
        const through = !map.real && r.e.links.find((l) => l.turn === 'straight'), stop = r.at(r.e.len);
        const turns = laneTurns(map, r), group = (turn) => { const l = r.e.links.find((k) => k.turn === turn); return l ? map.world.edges[l.to].group : -1; };
        const face = stop.yaw + Math.PI;
        if (through) {
          // Pole on the far kerb, arm back over the lanes; a head for each lane.
          const conn = map.ribbons[through.to], out = map.ribbons[conn.e.to], foot = out.at(6.5, out.half + 0.9), w = r.e.width / r.e.lanes, conEnd = conn.at(conn.e.len), start = conn.at(0);
          const shift = (start.x - stop.x) * Math.sin(stop.yaw) - (start.y - stop.y) * Math.cos(stop.yaw);                    // where the through path starts across the approach
          const land = (conEnd.x - out.at(0).x) * Math.sin(out.at(0).yaw) - (conEnd.y - out.at(0).y) * Math.cos(out.at(0).yaw);   // and where it ends across the exit
          b.add(place(new THREE.CylinderGeometry(0.09, 0.15, 6.6, 10).translate(0, 3.3, 0), foot, face), pole);
          const lanes = turns.map((t, i) => ({ t, d: Math.max(-out.half + 0.4, -r.half + (i + 0.5) * w - shift + land) }));
          const tip = out.at(6.5, Math.min(...lanes.map((l) => l.d)) - 0.6);
          b.add(tube([foot.x, 6.35, -foot.y], [tip.x, 6.55, -tip.y], 0.075, 8), pole);
          lanes.forEach(({ t, d }) => {
            const onlyLeft = t.has('left') && !t.has('straight');
            head(out.at(6.5 - 0.16, d), face, 5.75, j.signal, onlyLeft ? group('left') : group('straight'), onlyLeft);
            if (t.has('left') && t.has('straight')) head(out.at(6.5 - 0.16, d - 0.7), face, 5.75, j.signal, group('left'), true);
          });
        }
        if (map.real) {
          // Real junctions come in every shape: the arm hangs over the approach itself, at its stop line.
          const s = Math.min(r.e.len, r.e.stop + 1.4), w = r.e.width / r.e.lanes, foot = r.at(s, r.half + 0.75), tip = r.at(s, -r.half + w * 0.3);
          b.add(place(new THREE.CylinderGeometry(0.08, 0.13, 6.4, 10).translate(0, 3.2, 0), foot, face), pole);
          b.add(tube([foot.x, 6.15, -foot.y], [tip.x, 6.3, -tip.y], 0.065, 8), pole);
          turns.forEach((t, i) => {
            const names = ['straight', 'left', 'right'].filter((n) => t.has(n)), main = names[0] ?? 'straight', turnsOnly = names.length === 1 && main !== 'straight';
            const of = (n) => { const g = group(n); return g >= 0 ? g : map.world.edges[r.e.links[0].to].group; };
            const seen = new Set();
            names.forEach((n) => { const g = of(n); if (seen.has(g)) return; seen.add(g); head(r.at(s - 0.12, -r.half + (i + 0.5) * w - (seen.size - 1) * 0.6), face, 5.55, j.signal, g, n === 'left' && (turnsOnly || seen.size > 1)); });
          });
        }
        // Near-side post with seconds left.
        const near = r.at(r.e.stop + 0.6, map.right(r, r.e.stop) + 0.55);
        b.add(place(new THREE.CylinderGeometry(0.055, 0.075, 3.4, 8).translate(0, 1.7 + KERB, 0), near, face), pole);
        const main = through || map.real && group('straight') >= 0 ? group('straight') : r.e.links.length ? map.world.edges[r.e.links[0].to].group : -1;
        const front = { ...near, x: near.x + Math.cos(face) * 0.16, y: near.y + Math.sin(face) * 0.16 };
        head(front, face, 2.75, j.signal, main, false);
        b.add(place(slab(0.14, 0.5, 0.62, 0, 3.66, 0), front, face), shell);
        const canvas = document.createElement('canvas');
        canvas.width = 64; canvas.height = 48;
        const texture = new THREE.CanvasTexture(canvas);
        texture.colorSpace = THREE.SRGBColorSpace;
        const panel = new THREE.Mesh(new THREE.PlaneGeometry(0.56, 0.42).rotateY(Math.PI / 2), new THREE.MeshBasicMaterial({ map: texture, toneMapped: false }));
        panel.position.set(front.x + Math.cos(face) * 0.08, 3.66, -(front.y + Math.sin(face) * 0.08));
        panel.rotation.y = face;
        this.group.add(panel);
        this.posts.push({ signal: j.signal, group: main, canvas, texture, shown: '' });
      }
    }
    if (!this.lamps.length) return;
    const frame = new THREE.Mesh(b.build(), propMaterial());
    frame.castShadow = true;
    this.group.add(frame);
    const lens = (geometry, list) => {
      const mesh = new THREE.InstancedMesh(geometry, new THREE.MeshBasicMaterial({ toneMapped: false }), Math.max(1, list.length));
      list.forEach(({ m, i }, k) => { mesh.setMatrixAt(k, m); mesh.setColorAt(k, new THREE.Color(DARK[this.lamps[i].color])); this.lamps[i].mesh = mesh; this.lamps[i].k = k; });
      mesh.count = list.length;
      this.group.add(mesh);
    };
    const arrow = new THREE.Shape([[-0.11, 0], [0, 0.11], [0, 0.04], [0.11, 0.04], [0.11, -0.04], [0, -0.04], [0, -0.11]].map(([x, y]) => new THREE.Vector2(x, y)));
    lens(new THREE.CircleGeometry(0.13, 18).rotateY(Math.PI / 2), discs);
    lens(new THREE.ShapeGeometry(arrow).rotateY(Math.PI / 2), arrows);
  }

  update(states) {
    if (!states?.length) return;
    const c = new THREE.Color(), touched = new Set();
    for (const l of this.lamps) {
      const on = states[l.signal]?.lights[l.group] === l.color;
      if (l.on === on) continue;
      l.on = on;
      l.mesh.setColorAt(l.k, on ? c.setRGB(...LIT[l.color]) : c.set(DARK[l.color]));
      touched.add(l.mesh);
    }
    for (const m of touched) m.instanceColor.needsUpdate = true;
    for (const p of this.posts) {
      const s = states[p.signal];
      if (!s) continue;
      const light = s.lights[p.group], left = s.left[p.group], text = s.locked ? '--' : left > 99 ? '99' : String(Math.max(0, left));
      if (p.shown === light + text) continue;
      p.shown = light + text;
      const g = p.canvas.getContext('2d');
      g.fillStyle = '#07090a';
      g.fillRect(0, 0, 64, 48);
      g.fillStyle = { R: '#ff4b3e', Y: '#ffc02e', G: '#3df08a' }[light];
      g.font = 'bold 40px "Consolas", "Menlo", monospace';
      g.textAlign = 'center';
      g.textBaseline = 'middle';
      g.fillText(text, 32, 26);
      p.texture.needsUpdate = true;
    }
  }

  // Changes when a gantry has to be put up or taken down.
  static key(map) { return JSON.stringify([map.world.junctions.map((j) => j.signal), map.world.edges.map((e) => (e.connector ? e.group : e.flow ?? 0)), [...map.bans]]); }

  // Signal whose head is nearest to the ray, within half a metre or so of it.
  pick(ray) {
    let best = null, close = Infinity;
    const p = new THREE.Vector3();
    for (const h of this.heads) {
      ray.closestPointToPoint(h.at, p);
      const along = p.distanceTo(ray.origin), off = p.distanceTo(h.at);
      if (off < 0.55 + along * 0.008 && along < close) { close = along; best = h; }
    }
    return best && { signal: best.signal, distance: close, at: best.at };
  }

  dispose() {
    this.group.traverse((o) => { o.geometry?.dispose(); if (o.material?.map) { o.material.map.dispose(); o.material.dispose(); } });
  }
}
