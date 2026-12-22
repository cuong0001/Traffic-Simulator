// Things the player puts down, and the see-through previews of them.
import * as THREE from '../vendor/three/three.module.js';
import { propGeometry, propMaterial } from './props.js';
import { ASPHALT, KERB, surfaceMaterial } from './surfaces.js';
import { MODELS } from './vehicles.js';

const OK = new THREE.Color(0x38f08a), NO = new THREE.Color(0xff4a3d);
export const MIX_COLORS = [0x36c5f0, 0x7bd88f, 0xf5c542, 0xf08a3c, 0xb98cff, 0xff5d5d, 0x5d8dff];

// What a place that attracts traffic looks like, by kind.
export const PLACES = { stadium: { name: 'Stadium', color: 0xb06cff }, school: { name: 'School Gate', color: 0x2fd6e6 }, mall: { name: 'Mall', color: 0xe06cff }, office: { name: 'Office', color: 0x5aa2ff } };

// A glowing pad that follows the road, with chevrons running along it, or from both ends to the middle.
export function zonePad(ribbon, z, color, inward = false) {
  const n = Math.max(1, Math.ceil((z.s1 - z.s0) / 2)), pos = [], uv = [], w = z.d1 - z.d0;
  for (let i = 0; i < n; i++) {
    const a = z.s0 + (z.s1 - z.s0) * i / n, b = z.s0 + (z.s1 - z.s0) * (i + 1) / n;
    const q = [[a, z.d0], [a, z.d1], [b, z.d1], [a, z.d0], [b, z.d1], [b, z.d0]];
    for (const [s, d] of q) { const p = ribbon.at(s, d); pos.push(p.x, p.z + 0.05, -p.y); uv.push(s - z.s0, d - z.d0); }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  const m = new THREE.ShaderMaterial({
    transparent: true, depthWrite: false, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: -6, polygonOffsetUnits: -6,
    uniforms: { uColor: { value: new THREE.Color(color) }, uClock: { value: 0 }, uSize: { value: new THREE.Vector2(z.s1 - z.s0, w) }, uOn: { value: 1 }, uPick: { value: 0 }, uInward: { value: inward ? 1 : 0 } },
    vertexShader: 'varying vec2 vP; void main() { vP = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
    fragmentShader: /* glsl */`
      uniform vec3 uColor; uniform float uClock, uOn, uPick, uInward; uniform vec2 uSize; varying vec2 vP;
      void main() {
        vec2 e = min(vP, uSize - vP); float rim = 1.0 - smoothstep(0.08, 0.22, min(e.x, e.y));
        float along = uInward > 0.5 ? uSize.x * 0.5 - abs(vP.x - uSize.x * 0.5) : vP.x, beat = uInward > 0.5 ? 0.75 + 0.25 * sin(uClock * 3.0) : 1.0;
        float across = abs(vP.y - uSize.y * 0.5), run = fract((along + across * 0.7) / 3.2 - uClock * 0.7 * uOn);
        float chevron = smoothstep(0.0, 0.05, run) * smoothstep(0.34, 0.28, run) * step(across, uSize.y * 0.5 - 0.35);
        float a = max(rim * 0.95, 0.16 + chevron * 0.42 * beat) * mix(0.45, 1.0, uOn);
        gl_FragColor = vec4(uColor * (1.0 + 0.5 * uPick), a + uPick * 0.12);
      }`,
  });
  const mesh = new THREE.Mesh(g, m);
  mesh.renderOrder = 3;
  mesh.frustumCulled = false;
  return mesh;
}

// The lay-by a place gets: a strip of asphalt let into the pavement. It is drawn
// before the ground and marks its pixels, and the ground leaves those out.
const TAPER = 9;
function layby(r, m) {
  const pos = [], edge = [], lo = Math.max(0.5, m.s0 - TAPER), hi = Math.min(r.e.len - 0.5, m.s1 + TAPER), wide = (s) => r.half + 0.05 + m.bay * Math.min(1, Math.max(0, (s - lo) / 3), Math.max(0, (hi - s) / 3));
  const n = Math.ceil((hi - lo) / 1.5), wall = [];
  for (let k = 0; k < n; k++) {
    const a = lo + (hi - lo) * k / n, b = lo + (hi - lo) * (k + 1) / n, p = [r.at(a, r.half - 0.3), r.at(a, wide(a)), r.at(b, wide(b)), r.at(b, r.half - 0.3)];
    for (const i of [0, 1, 2, 0, 2, 3]) { pos.push(p[i].x, p[i].z + 0.004, -p[i].y); edge.push(i === 1 || i === 2 ? 0 : -m.bay); }
    for (const [q, up] of [[p[1], 0], [p[2], 0], [p[2], 1], [p[1], 0], [p[2], 1], [p[1], 1]]) wall.push(q.x, q.z + up * KERB, -q.y);
  }
  const make = (v, e, material, normal) => {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(v, 3));
    g.setAttribute('aEdge', new THREE.Float32BufferAttribute(e, 1));
    if (normal) g.setAttribute('normal', new THREE.Float32BufferAttribute(v.map((_, i) => (i % 3 === 1 ? 1 : 0)), 3)); else g.computeVertexNormals();
    const mesh = new THREE.Mesh(g, material);
    mesh.receiveShadow = true;
    return mesh;
  };
  const bed = make(pos, edge, surfaceMaterial('bay', ASPHALT, { side: THREE.DoubleSide, stencilWrite: true, stencilRef: 1, stencilZPass: THREE.ReplaceStencilOp }), true);
  bed.renderOrder = -5;
  const kerb = make(wall, new Array(wall.length / 3).fill(0), new THREE.MeshStandardMaterial({ color: 0x8f8f8a, roughness: 0.9, side: THREE.DoubleSide }), false);
  const group = new THREE.Group();
  group.add(bed, kerb);
  return group;
}

// A name that floats over a place and always faces the camera.
function nameplate(text, color) {
  const c = document.createElement('canvas'), g = c.getContext('2d'), font = '600 44px Bahnschrift, "Segoe UI", sans-serif';
  g.font = font;
  const w = c.width = Math.ceil(g.measureText(text).width) + 56, h = c.height = 72;
  g.font = font;
  g.fillStyle = 'rgba(21,24,27,.92)';
  g.beginPath(); g.roundRect(0, 0, w, h, 14); g.fill();
  g.fillStyle = '#' + color.toString(16).padStart(6, '0');
  g.fillRect(14, 16, 8, 40);
  g.fillStyle = '#f2f3ef'; g.textBaseline = 'middle'; g.fillText(text, 36, 38);
  const map = new THREE.CanvasTexture(c);
  map.colorSpace = THREE.SRGBColorSpace;
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map, transparent: true, depthWrite: false, toneMapped: false, sizeAttenuation: false }));
  s.scale.set(w / h * 0.034, 0.034, 1);
  s.center.set(0.5, 0);
  s.renderOrder = 9;
  return s;
}

export class Items {
  constructor(map) {
    this.map = map;
    this.magnets = new Map();   // id -> {magnet, group, pad}
    this.onBays = () => {};     // told when lay-bys come or go: whatever stands there has to move
    this.group = new THREE.Group();
    this.zones = new Map();
    this.obstacles = [];
    this.meshes = {};
    for (const [kind, model] of [['cone', 'cone'], ['barrier', 'barrier']]) {
      const mesh = new THREE.InstancedMesh(propGeometry(model), propMaterial(), 2000);
      mesh.count = 0;
      mesh.castShadow = mesh.receiveShadow = true;
      mesh.frustumCulled = false;
      this.meshes[kind] = mesh;
      this.group.add(mesh);
    }
    this.wall = new THREE.Vector3();
  }

  set(items) {
    this.obstacles = items.obstacles;
    this.setMagnets(items.magnets ?? []);
    const m = new THREE.Matrix4(), q = new THREE.Quaternion(), up = new THREE.Vector3(0, 1, 0), one = new THREE.Vector3(1, 1, 1);
    for (const mesh of Object.values(this.meshes)) mesh.count = 0;
    for (const o of items.obstacles) {
      const mesh = this.meshes[o.kind];
      if (mesh.count < 2000) mesh.setMatrixAt(mesh.count++, m.compose(new THREE.Vector3(o.x, o.z, -o.y), q.setFromAxisAngle(up, o.yaw), one));
    }
    for (const mesh of Object.values(this.meshes)) mesh.instanceMatrix.needsUpdate = true;
    const keep = new Set();
    for (const z of items.zones) {
      keep.add(z.id);
      let e = this.zones.get(z.id);
      if (!e) {
        e = { mesh: zonePad(this.map.ribbons[z.edge], z, 0x36c5f0) };
        e.mesh.renderOrder = 3;
        this.zones.set(z.id, e);
        this.group.add(e.mesh);
      }
      e.zone = z;
      // The pad takes the colour of whatever it mostly makes.
      e.mesh.material.uniforms.uColor.value.set(MIX_COLORS[z.mix.indexOf(Math.max(...z.mix))]);
      e.mesh.material.uniforms.uOn.value = z.active ? 1 : 0;
    }
    for (const [id, e] of this.zones) if (!keep.has(id)) { this.group.remove(e.mesh); e.mesh.geometry.dispose(); e.mesh.material.dispose(); this.zones.delete(id); }
  }

  setMagnets(list) {
    const keep = new Set(), key = (m) => [m.edge, m.s0, m.s1, m.bay, m.kind, m.label].join('|');
    let moved = false;
    for (const m of list) {
      keep.add(m.id);
      const old = this.magnets.get(m.id);
      if (old && key(old.magnet) === key(m)) { old.magnet = m; continue; }
      if (old) this.drop(old);
      const r = this.map.ribbons[m.edge], { name, color } = PLACES[m.kind] ?? PLACES.mall, group = new THREE.Group(), mid = r.at((m.s0 + m.s1) / 2, r.half + m.bay / 2);
      const pad = zonePad(r, { s0: m.s0, s1: m.s1, d0: -r.half + 0.1, d1: r.half + m.bay }, color, true), sign = nameplate(m.label || name, color);
      sign.position.set(mid.x, mid.z + 7, -mid.y);
      group.add(pad, sign);
      if (m.bay > 0) group.add(layby(r, m));
      this.group.add(group);
      this.magnets.set(m.id, { magnet: m, group, pad });
      moved = true;
    }
    for (const [id, e] of this.magnets) if (!keep.has(id)) { this.drop(e); this.magnets.delete(id); moved = true; }
    if (moved) this.onBays([...this.magnets.values()].map((e) => e.magnet).filter((m) => m.bay > 0).map((m) => ({ ribbon: this.map.ribbons[m.edge], s0: m.s0 - TAPER, s1: m.s1 + TAPER, width: m.bay })));
  }
  drop(e) {
    this.group.remove(e.group);
    e.group.traverse((o) => { if (!o.isSprite) o.geometry?.dispose(); o.material?.map?.dispose(); o.material?.dispose(); });
  }

  update(clock, picked, magnet) {
    for (const [id, e] of this.magnets) { e.pad.material.uniforms.uClock.value = clock; e.pad.material.uniforms.uPick.value = id === magnet ? 1 : 0; }
    for (const [id, e] of this.zones) { e.mesh.material.uniforms.uClock.value = clock; e.mesh.material.uniforms.uPick.value = id === picked ? 1 : 0; }
  }

  zoneAt(edge, s, d) {
    for (const { zone: z } of [...this.zones.values()].reverse()) if (z.edge === edge && s >= z.s0 && s <= z.s1 && d >= z.d0 && d <= z.d1) return z;
    return null;
  }
  magnetAt(edge, s, d) {
    for (const { magnet: m } of this.magnets.values()) if (m.edge === edge && s >= m.s0 && s <= m.s1) return m;
    return null;
  }
  obstacleAt(x, y, within = 0.9) {
    let best = null, close = within;
    for (const o of this.obstacles) { const d = Math.hypot(o.x - x, o.y - y); if (d < close) { close = d; best = o; } }
    return best;
  }
}

// Holograms: the model itself, seen through, green where it fits and red where it does not.
export class Ghosts {
  constructor() {
    this.group = new THREE.Group();
    this.material = new THREE.ShaderMaterial({
      transparent: true, depthWrite: false, side: THREE.DoubleSide, uniforms: { uColor: { value: OK.clone() }, uClock: { value: 0 } },
      vertexShader: /* glsl */`
        varying vec3 vN, vV; varying float vY;
        void main() {
          mat4 at = modelMatrix;
          #ifdef USE_INSTANCING
            at = modelMatrix * instanceMatrix;
          #endif
          vec4 w = at * vec4(position, 1.0); vN = normalize(mat3(at) * normal); vV = normalize(cameraPosition - w.xyz); vY = w.y;
          gl_Position = projectionMatrix * viewMatrix * w;
        }`,
      fragmentShader: /* glsl */`
        uniform vec3 uColor; uniform float uClock; varying vec3 vN, vV; varying float vY;
        void main() {
          float rim = pow(1.0 - abs(dot(normalize(vN), normalize(vV))), 2.0), scan = 0.5 + 0.5 * sin(vY * 34.0 - uClock * 5.0);
          gl_FragColor = vec4(uColor * (0.75 + rim), 0.22 + 0.55 * rim + 0.12 * scan);
        }`,
    });
    this.vehicles = MODELS.map((model) => { const m = new THREE.Mesh(model(false), this.material); m.visible = false; m.renderOrder = 7; this.group.add(m); return m; });
    this.rows = {};
    for (const kind of ['cone', 'barrier']) {
      const m = new THREE.InstancedMesh(propGeometry(kind), this.material, 200);
      m.count = 0; m.renderOrder = 7; m.frustumCulled = false;
      this.rows[kind] = m;
      this.group.add(m);
    }
    this.pad = null;
  }
  clear() {
    for (const v of this.vehicles) v.visible = false;
    for (const r of Object.values(this.rows)) r.count = 0;
    for (const p of this.pins ?? []) p.visible = false;
    if (this.pad) { this.group.remove(this.pad); this.pad.geometry.dispose(); this.pad.material.dispose(); this.pad = null; }
  }
  vehicle(cls, p, ok) {
    this.clear();
    const m = this.vehicles[cls];
    if (!m) return;
    m.visible = true;
    m.position.set(p.x, (p.z ?? 0) + 0.02, -p.y);
    m.rotation.set(0, p.yaw ?? 0, 0);
    this.material.uniforms.uColor.value.copy(ok ? OK : NO);
  }
  row(kind, list, ok) {
    this.clear();
    const mesh = this.rows[kind], m = new THREE.Matrix4();
    mesh.count = Math.min(200, list.length);
    for (let i = 0; i < mesh.count; i++) mesh.setMatrixAt(i, m.makeRotationY(list[i].yaw).setPosition(list[i].x, (list[i].z ?? 0) + 0.02, -list[i].y));
    mesh.instanceMatrix.needsUpdate = true;
    this.material.uniforms.uColor.value.copy(ok ? OK : NO);
  }
  zone(ribbon, z, ok, color = 0x38f08a, inward = false) {
    this.clear();
    this.pad = zonePad(ribbon, z, ok ? color : 0xff4a3d, inward);
    this.group.add(this.pad);
  }
  // Where a rescue starts and where it is going.
  flags(from, to, ok = true) {
    this.clear();
    this.material.uniforms.uColor.value.copy(ok ? OK : NO);
    if (!this.pins) {
      const g = new THREE.CylinderGeometry(0.12, 0.12, 9, 8).translate(0, 4.5, 0);
      this.pins = [0, 1].map(() => { const p = new THREE.Group(), pole = new THREE.Mesh(g, this.material), top = new THREE.Mesh(new THREE.SphereGeometry(1.1, 20, 14).translate(0, 9.8, 0), this.material), foot = new THREE.Mesh(new THREE.RingGeometry(2.2, 2.9, 40).rotateX(-Math.PI / 2).translate(0, 0.12, 0), this.material); p.add(pole, top, foot); this.group.add(p); p.traverse((o) => { o.renderOrder = 7; }); return p; });
    }
    [from, to].forEach((q, i) => { this.pins[i].visible = !!q; if (q) this.pins[i].position.set(q.x, q.z ?? 0, -q.y); });
  }
  update(clock) { this.material.uniforms.uClock.value = clock; if (this.pad) this.pad.material.uniforms.uClock.value = clock; }
}

// Ring under the selected vehicle.
export class Ring {
  constructor() {
    this.mesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1).rotateX(-Math.PI / 2), new THREE.ShaderMaterial({
      transparent: true, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -8, polygonOffsetUnits: -8, uniforms: { uClock: { value: 0 } },
      vertexShader: 'varying vec2 vP; void main() { vP = uv * 2.0 - 1.0; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
      fragmentShader: /* glsl */`
        uniform float uClock; varying vec2 vP;
        void main() {
          float r = length(vP), a = atan(vP.y, vP.x);
          float ring = smoothstep(0.84, 0.86, r) * smoothstep(0.92, 0.90, r), dash = smoothstep(0.95, 0.97, r) * step(0.5, fract(a * 1.909 + uClock * 0.4)) * step(r, 1.0);
          gl_FragColor = vec4(0.25, 0.85, 1.0, max(ring, dash * 0.8) + 0.10 * smoothstep(0.0, 0.8, r) * step(r, 0.86));
        }`,
    }));
    this.mesh.renderOrder = 3;
    this.mesh.visible = false;
  }
  show(p, radius, clock) {
    this.mesh.visible = !!p;
    if (!p) return;
    this.mesh.position.set(p.x, p.z + 0.06, -p.y);
    this.mesh.scale.setScalar(radius * 2);
    this.mesh.material.uniforms.uClock.value = clock;
  }
}
