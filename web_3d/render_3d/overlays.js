// Drawn over the road: what is being edited, what is closed, and the way a
// rescue vehicle takes.
import * as THREE from '../vendor/three/three.module.js';
import { zonePad } from './items.js';
import { FLOW } from './roadmap.js';

const AMBER = 0xffc02e, RED = 0xff4a3d;
const flat = { transparent: true, depthWrite: false, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: -7, polygonOffsetUnits: -7 };
const whole = (r, over = 0) => ({ s0: 0.3, s1: r.e.len - 0.3, d0: -r.half - over, d1: r.half + over });

// A strip along several ribbons in a row, measured from the start of the first.
export function routeGeometry(ribbons, half, last) {
  const pos = [], uv = [];
  let base = 0;
  ribbons.forEach((r, i) => {
    const end = i === ribbons.length - 1 && last !== undefined ? Math.min(last, r.e.len) : r.e.len, n = Math.max(1, Math.ceil(end / (r.e.connector ? 1.2 : 3)));
    for (let k = 0; k < n; k++) {
      const a = end * k / n, b = end * (k + 1) / n;
      for (const [s, d] of [[a, -half], [a, half], [b, half], [a, -half], [b, half], [b, -half]]) { const p = r.at(s, d); pos.push(p.x, p.z + 0.09, -p.y); uv.push(base + s, d / half); }
    }
    base += end;
  });
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  return { geometry: g, length: base };
}

export class Overlays {
  constructor(map) {
    this.map = map;
    this.group = new THREE.Group();
    this.edit = new THREE.Group();         // the street or junction being edited
    this.shut = new THREE.Group();         // closed streets
    this.routes = new Map();               // vehicle -> ribbon of light
    this.group.add(this.edit, this.shut);
    this.rings = [];
  }

  wipe(group) { for (const m of [...group.children]) { group.remove(m); m.geometry.dispose(); m.material.dispose(); } }

  // The ribbons of a street in use, with arrows the way traffic goes.
  street(id) {
    this.wipe(this.edit);
    this.shown = id === null ? '' : 's' + id;
    if (id === null) return;
    for (const r of this.map.streets) if (this.map.streetOf(r.e.id) === id) {
      const pad = zonePad(r, whole(r, 0.3), r.e.flow === FLOW.shut ? RED : AMBER);
      if (r.e.flow === FLOW.shut) pad.material.uniforms.uOn.value = 0;
      this.edit.add(pad);
    }
  }
  junction(id) {
    this.wipe(this.edit);
    this.shown = id === null ? '' : 'j' + id;
    if (id === null) return;
    const j = this.map.world.junctions[id], line = j.roundabout ? [] : this.map.outline(j);
    const ring = line.length > 2 ? line : Array.from({ length: 40 }, (_, k) => [j.x + Math.cos(k * Math.PI / 20) * (j.r + 1), j.y + Math.sin(k * Math.PI / 20) * (j.r + 1)]);
    const g = new THREE.ShapeGeometry(new THREE.Shape(ring.map(([x, y]) => new THREE.Vector2(x, y)))).rotateX(-Math.PI / 2).translate(0, 0.07, 0);
    const m = new THREE.Mesh(g, new THREE.MeshBasicMaterial({ ...flat, color: AMBER, opacity: 0.34, toneMapped: false }));
    m.renderOrder = 3;
    this.edit.add(m);
  }
  // After a change to the roads: closed ones in red, and the one being edited as it is now.
  refresh() {
    this.wipe(this.shut);
    for (const r of this.map.streets) if (r.e.flow) {
      const pad = zonePad(r, whole(r), r.e.flow === FLOW.shut ? RED : 0xff8a2a);
      pad.material.uniforms.uOn.value = r.e.flow === FLOW.shut ? 0 : 1;
      this.shut.add(pad);
    }
    if (this.shown?.[0] === 's') this.street(+this.shown.slice(1));
    if (this.shown?.[0] === 'j') this.junction(+this.shown.slice(1));
  }

  // `missions` from the simulation, `where(id)` the place of a vehicle on screen.
  rescue(missions, where, clock) {
    const live = new Set();
    let n = 0;
    for (const m of missions) {
      const at = m.phase === 'driving' || m.phase === 'arrived' ? where(m.id) : null;
      if (!at) continue;
      this.ring(n++, at, clock);
      if (m.phase !== 'driving' || !m.path.length) continue;
      live.add(m.id);
      let route = this.routes.get(m.id);
      const key = m.path.join();
      if (route?.key !== key) {
        if (route) { this.group.remove(route.mesh); route.mesh.geometry.dispose(); }
        const ribbons = m.path.map((e) => this.map.ribbons[e]), { geometry, length } = routeGeometry(ribbons, 0.75, m.path.at(-1) === m.to && !m.leaves ? m.s : undefined);
        const mesh = new THREE.Mesh(geometry, route?.mesh.material ?? routeMaterial());
        mesh.renderOrder = 4;
        mesh.frustumCulled = false;
        this.group.add(mesh);
        this.routes.set(m.id, route = { key, mesh, ribbons, length });
      }
      const u = route.mesh.material.uniforms, first = route.ribbons[0].project(at.x, at.y);
      u.uFrom.value = first.s;
      u.uClock.value = clock;
      u.uLength.value = route.length;
    }
    for (const [id, r] of this.routes) if (!live.has(id)) { this.group.remove(r.mesh); r.mesh.geometry.dispose(); r.mesh.material.dispose(); this.routes.delete(id); }
    for (let k = n; k < this.rings.length; k++) this.rings[k].visible = false;
  }
  // Circles that run outwards: here is somebody everyone makes way for.
  ring(k, at, clock) {
    if (!this.rings[k]) {
      const m = new THREE.Mesh(new THREE.PlaneGeometry(56, 56).rotateX(-Math.PI / 2), new THREE.ShaderMaterial({
        ...flat, blending: THREE.AdditiveBlending, uniforms: { uClock: { value: 0 } },
        vertexShader: 'varying vec2 vP; void main() { vP = uv * 2.0 - 1.0; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
        fragmentShader: /* glsl */`uniform float uClock; varying vec2 vP;
          void main() {
            float r = length(vP), a = 0.0;
            for (int i = 0; i < 2; i++) { float t = fract(uClock * 0.55 + float(i) * 0.5); a += smoothstep(0.035, 0.0, abs(r - t)) * (1.0 - t) * smoothstep(0.05, 0.2, t); }
            vec3 c = fract(uClock * 1.7) < 0.5 ? vec3(1.0, 0.15, 0.15) : vec3(0.15, 0.4, 1.0);
            gl_FragColor = vec4(c * a * 0.85, 1.0);
          }`,
      }));
      m.renderOrder = 4;
      this.rings[k] = m;
      this.group.add(m);
    }
    const m = this.rings[k];
    m.visible = true;
    m.position.set(at.x, at.z + 0.1, -at.y);
    m.material.uniforms.uClock.value = clock;
  }

  update(clock) { for (const g of [this.edit, this.shut]) for (const m of g.children) if (m.material.uniforms) m.material.uniforms.uClock.value = clock; }
  dispose() { this.group.traverse((o) => { o.geometry?.dispose(); o.material?.dispose(); }); }
}

const routeMaterial = () => new THREE.ShaderMaterial({
  ...flat, uniforms: { uClock: { value: 0 }, uFrom: { value: 0 }, uLength: { value: 1 } },
  vertexShader: 'varying vec2 vP; void main() { vP = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
  fragmentShader: /* glsl */`uniform float uClock, uFrom, uLength; varying vec2 vP;
    void main() {
      if (vP.x < uFrom) discard;                           // behind the vehicle
      float across = abs(vP.y), k = fract(vP.x / 14.0 - uClock * 0.9);
      vec3 c = mix(vec3(0.08, 0.32, 1.0), vec3(1.0, 0.10, 0.12), smoothstep(0.42, 0.5, k) * smoothstep(1.0, 0.92, k));
      float edge = smoothstep(1.0, 0.72, across), core = smoothstep(0.35, 0.0, across);
      gl_FragColor = vec4(c * (1.0 + core * 0.8), edge * (0.55 + 0.35 * core) * smoothstep(0.0, 2.0, uLength - vP.x + 1.0));
    }`,
});
