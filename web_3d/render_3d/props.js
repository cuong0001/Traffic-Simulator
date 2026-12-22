// Street furniture: modelled once, drawn with instancing.
import * as THREE from '../vendor/three/three.module.js';
import { Builder, LAMP, box, loft, slab, tube } from './kit.js';

export const glow = { uNight: { value: 0 }, uClock: { value: 0 } };

// Colour, gloss and lamps per vertex, as for vehicles but without moving parts.
let shared;
export function propMaterial() {
  if (shared) return shared;
  const m = shared = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 1, metalness: 1 });
  m.onBeforeCompile = (sh) => {
    Object.assign(sh.uniforms, glow);
    sh.vertexShader = sh.vertexShader
      .replace('#include <common>', '#include <common>\nattribute vec4 aMat; varying vec4 vMat;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvMat = aMat;');
    sh.fragmentShader = sh.fragmentShader
      .replace('#include <common>', '#include <common>\nvarying vec4 vMat; uniform float uNight, uClock;')
      .replace('#include <roughnessmap_fragment>', 'float roughnessFactor = vMat.x;')
      .replace('#include <metalnessmap_fragment>', 'float metalnessFactor = vMat.y;')
      .replace('#include <emissivemap_fragment>', /* glsl */`
        totalEmissiveRadiance += diffuseColor.rgb * vec3(1.0, 0.76, 0.5) * uNight * (0.05 + 0.12 * max(0.0, dot(normal, viewMatrix[1].xyz)));
        if (vMat.w > 7.5) totalEmissiveRadiance += vec3(1.0, 0.82, 0.55) * 5.0 * uNight;
        else if (vMat.w > 6.5) totalEmissiveRadiance += diffuseColor.rgb * (0.25 + 1.6 * uNight);
        else if (vMat.w > 5.5) totalEmissiveRadiance += vec3(1.0, 0.45, 0.02) * 3.5 * step(0.5, fract(uClock));`);
  };
  m.customProgramCacheKey = () => 'prop';
  return m;
}

const C = {
  pole: { color: 0x4a5056, rough: 0.5, metal: 0.6 }, concrete: { color: 0x9c9a94, rough: 0.92, metal: 0 }, bark: { color: 0x4b3a2b, rough: 1, metal: 0 },
  orange: { color: 0xf0560f, rough: 0.6, metal: 0 }, white: { color: 0xeeeeea, rough: 0.45, metal: 0 }, red: { color: 0xc8231c, rough: 0.5, metal: 0 },
  dark: { color: 0x24282c, rough: 0.6, metal: 0.2 }, wood: { color: 0x8a6239, rough: 0.8, metal: 0 }, glass: { color: 0x9fb6bd, rough: 0.05, metal: 0.4 },
  street: { color: 0xfff1d6, rough: 0.3, metal: 0, lamp: 8 }, flash: { color: 0xffa31a, rough: 0.3, metal: 0, lamp: 6 }, lit: { color: 0xf4f7fa, rough: 0.4, metal: 0, lamp: LAMP.always },
};
const leaf = (hex) => ({ color: hex, rough: 0.95, metal: 0 });

function blob(r, x, y, z, seed, detail = 1) {              // a lumpy ball of leaves
  const g = new THREE.IcosahedronGeometry(r, detail), p = g.attributes.position;
  for (let i = 0; i < p.count; i++) {
    const n = Math.sin(p.getX(i) * 5.1 + seed) * Math.cos(p.getZ(i) * 4.3 + seed * 2) * Math.sin(p.getY(i) * 4.7 - seed);
    const k = 1 + 0.22 * n;
    p.setXYZ(i, p.getX(i) * k, p.getY(i) * k * 0.88, p.getZ(i) * k);
  }
  g.translate(x, y, z).computeVertexNormals();
  return g;
}

const MODELS = {
  tree() {
    const b = new Builder();
    b.add(new THREE.CylinderGeometry(0.1, 0.17, 2.4, 7).translate(0, 1.2, 0), C.bark);
    b.add(tube([0, 2, 0], [0.7, 3.2, 0.3], 0.06, 5), C.bark).add(tube([0, 2.1, 0], [-0.6, 3.3, -0.4], 0.06, 5), C.bark);
    b.add(blob(1.5, 0, 4.2, 0, 1), leaf(0x3b6b2a)).add(blob(1.15, 1.0, 3.6, 0.5, 2), leaf(0x4b7d31)).add(blob(1.1, -0.9, 3.7, -0.5, 3), leaf(0x315c26)).add(blob(0.95, 0.1, 5.2, 0.3, 4), leaf(0x578a38));
    return b;
  },
  poplar() {
    const b = new Builder();
    b.add(new THREE.CylinderGeometry(0.09, 0.14, 2, 6).translate(0, 1, 0), C.bark);
    b.add(blob(1.0, 0, 2.7, 0, 5).scale(1, 1.0, 1), leaf(0x2f5a2a)).add(blob(0.95, 0.05, 3.9, 0, 6), leaf(0x3a6a31)).add(blob(0.72, 0, 5.1, 0.05, 7), leaf(0x457938)).add(blob(0.42, 0, 6.0, 0, 8), leaf(0x4f8640));
    return b;
  },
  palm() {
    const b = new Builder();
    for (let i = 0; i < 6; i++) b.add(new THREE.CylinderGeometry(0.13 - i * 0.008, 0.15 - i * 0.008, 1.05, 7).translate(Math.sin(i * 0.35) * 0.12, 0.5 + i, 0), { color: i % 2 ? 0x8a7a64 : 0x7d6e59, rough: 1, metal: 0 });
    for (let k = 0; k < 11; k++) {
      const a = (k / 11) * Math.PI * 2, tilt = k % 2 ? 0.25 : 0.55;
      const g = new THREE.BufferGeometry(), v = [];
      const at = (t) => [Math.cos(a) * t * 2.5, 6.05 + Math.sin(tilt * 2) * t * 1.1 - t * t * 1.9, Math.sin(a) * t * 2.5];
      for (let i = 0; i < 6; i++) {
        const p = at(i / 6), q = at((i + 1) / 6), w0 = 0.34 * Math.sin(Math.PI * (i / 6 * 0.85 + 0.12)), w1 = 0.34 * Math.sin(Math.PI * ((i + 1) / 6 * 0.85 + 0.12)), sx = -Math.sin(a), sz = Math.cos(a);
        for (const side of [1, -1]) {
          const e = [p[0] + sx * w0 * side, p[1] - 0.12, p[2] + sz * w0 * side], f = [q[0] + sx * w1 * side, q[1] - 0.12, q[2] + sz * w1 * side];
          const tri = [p, q, f, p, f, e];
          v.push(...tri.flat(), ...[p, f, q, p, e, f].flat());
        }
      }
      g.setAttribute('position', new THREE.Float32BufferAttribute(v, 3));
      g.computeVertexNormals();
      b.add(g, leaf(k % 3 ? 0x4a7a2f : 0x5d8d3a));
    }
    return b;
  },
  shrub() {
    const b = new Builder();
    b.add(blob(0.55, 0, 0.36, 0, 9, 1), leaf(0x44702f)).add(blob(0.42, 0.5, 0.28, 0.2, 10, 1), leaf(0x557f36)).add(blob(0.36, -0.45, 0.26, -0.15, 11, 1), leaf(0x3a6229));
    for (let i = 0; i < 7; i++) b.add(new THREE.IcosahedronGeometry(0.06, 0).translate(Math.sin(i * 2.4) * 0.45, 0.62 + (i % 3) * 0.08, Math.cos(i * 2.4) * 0.3), { color: [0xe04f6d, 0xf0b429, 0xf3f0ea][i % 3], rough: 0.8, metal: 0 });
    return b;
  },
  lamp() {                                                   // the arm reaches towards -z, over the road
    const b = new Builder();
    b.add(new THREE.CylinderGeometry(0.16, 0.2, 0.5, 10).translate(0, 0.25, 0), C.dark);
    b.add(new THREE.CylinderGeometry(0.055, 0.1, 7.6, 8).translate(0, 4, 0), C.pole);
    b.add(tube([0, 7.7, 0], [0, 8.3, -0.9], 0.05), C.pole).add(tube([0, 8.3, -0.9], [0, 8.4, -2.2], 0.045), C.pole);
    b.add(slab(0.34, 0.12, 0.95, 0, 8.42, -2.5), C.dark).add(box(0.26, 0.03, 0.8, 0, 8.345, -2.5), C.street);
    return b;
  },
  shelter() {                                                // open side towards -z
    const b = new Builder();
    b.add(slab(5.2, 0.12, 1.9, 0, 2.62, 0), C.dark);
    for (const x of [-2.4, 0, 2.4]) b.add(tube([x, 0, 0.75], [x, 2.6, 0.75], 0.05), C.pole);
    b.add(box(4.9, 1.9, 0.03, 0, 1.45, 0.78), C.glass).add(box(0.03, 1.9, 1.4, -2.5, 1.45, 0.05), C.glass);
    b.add(slab(0.12, 2.1, 1.35, 2.5, 1.35, 0.05), C.dark).add(box(0.14, 1.8, 1.15, 2.5, 1.35, 0.05), { color: 0x3f8fd0, rough: 0.4, metal: 0, lamp: LAMP.always });
    b.add(box(0.145, 0.5, 0.95, 2.5, 1.7, 0.05), { color: 0xf5c542, rough: 0.4, metal: 0, lamp: LAMP.always });
    b.add(slab(3.2, 0.07, 0.42, -0.4, 0.5, 0.45), C.wood);
    for (const x of [-1.8, 1]) b.add(box(0.06, 0.46, 0.36, x, 0.23, 0.45), C.pole);
    b.add(tube([3.4, 0, -0.5], [3.4, 2.9, -0.5], 0.045), C.pole).add(slab(0.06, 0.6, 0.6, 3.4, 2.75, -0.5), { color: 0x1565b8, rough: 0.4, metal: 0, lamp: LAMP.always });
    b.add(box(0.07, 0.24, 0.36, 3.4, 2.78, -0.5), C.white);
    return b;
  },
  cone() {
    const b = new Builder();
    b.add(slab(0.42, 0.05, 0.42, 0, 0.025, 0, 0.015), C.dark);
    const ring = (y0, y1, c) => { const r = (y) => 0.155 - y * 0.17; b.add(new THREE.CylinderGeometry(r(y1), r(y0), y1 - y0, 14, 1).translate(0, (y0 + y1) / 2 + 0.05, 0), c); };
    ring(0, 0.2, C.orange); ring(0.2, 0.33, C.white); ring(0.33, 0.45, C.orange); ring(0.45, 0.55, C.white); ring(0.55, 0.7, C.orange);
    return b;
  },
  barrier() {                                                // long side across the road
    const b = new Builder();
    for (const z of [-0.8, 0.8]) { b.add(tube([-0.24, 0, z], [0, 1.0, z], 0.03), C.pole).add(tube([0.24, 0, z], [0, 1.0, z], 0.03), C.pole); b.add(new THREE.CylinderGeometry(0.09, 0.09, 0.07, 10).rotateZ(Math.PI / 2).translate(0, 1.13, z), C.flash); }
    for (const y of [0.45, 0.85]) for (let k = 0; k < 8; k++) b.add(box(0.05, 0.22, 0.2375, 0, y, -0.83 + k * 0.2375), k % 2 ? C.red : C.white);
    return b;
  },
  bollard() {
    const b = new Builder();
    b.add(new THREE.CylinderGeometry(0.07, 0.08, 0.85, 10).translate(0, 0.42, 0), C.dark).add(new THREE.CylinderGeometry(0.075, 0.075, 0.09, 10).translate(0, 0.7, 0), C.white);
    return b;
  },
  bench() {
    const b = new Builder();
    for (const z of [-0.16, 0, 0.16]) b.add(box(1.7, 0.05, 0.12, 0, 0.46, z), C.wood);
    for (const y of [0.66, 0.82]) b.add(box(1.7, 0.1, 0.04, 0, y, 0.27), C.wood);
    for (const x of [-0.7, 0.7]) b.add(box(0.06, 0.46, 0.5, x, 0.23, 0.02), C.dark).add(box(0.06, 0.5, 0.05, x, 0.68, 0.3), C.dark);
    return b;
  },
  worksSign() {                                              // face towards -x
    const b = new Builder();
    b.add(tube([0, 0, -0.4], [0, 2.4, -0.4], 0.04), C.pole).add(tube([0, 0, 0.4], [0, 2.4, 0.4], 0.04), C.pole);
    const tri = (r, x, c) => b.add(new THREE.CylinderGeometry(r, r, 0.03, 3).rotateY(Math.PI / 2 * 0).rotateX(Math.PI / 2).rotateY(Math.PI / 2).rotateX(0).translate(x, 2.3, 0), c);
    tri(0.95, 0, C.red); tri(0.72, -0.02, { color: 0xf3c11b, rough: 0.5, metal: 0 });
    b.add(slab(0.05, 0.4, 0.11, -0.05, 2.35, 0), C.dark).add(slab(0.05, 0.1, 0.11, -0.05, 2.02, 0), C.dark);
    b.add(slab(0.05, 0.4, 1.3, 0, 1.35, 0), C.orange);
    return b;
  },
  arrowBoard() {
    const b = new Builder();
    b.add(slab(2.4, 0.4, 1.5, 0.6, 0.6, 0), C.orange).add(tube([0, 0.7, -0.6], [0, 2, -0.6], 0.05), C.pole).add(tube([0, 0.7, 0.6], [0, 2, 0.6], 0.05), C.pole);
    b.add(slab(0.12, 1.5, 2.5, -0.1, 2.6, 0), C.dark);
    const dot = (y, z) => b.add(new THREE.CylinderGeometry(0.09, 0.09, 0.05, 10).rotateZ(Math.PI / 2).translate(-0.18, y, z), C.flash);
    for (let k = 0; k < 6; k++) dot(2.6, -0.9 + k * 0.34);                    // points left: that is where the traffic has to go
    for (const k of [1, 2]) { dot(2.6 + k * 0.24, -0.9 + k * 0.26); dot(2.6 - k * 0.24, -0.9 + k * 0.26); }
    for (const z of [-0.8, 0.8]) b.add(new THREE.TorusGeometry(0.22, 0.09, 6, 14).translate(0.7, 0.3, z), C.dark);
    return b;
  },
  railPost() { const b = new Builder(); b.add(box(0.12, 0.72, 0.08, 0, 0.36, 0), C.pole); return b; },
  person() {
    const b = new Builder();
    const cloth = { color: 0xffffff, rough: 0.9, metal: 0 }, dark = { color: 0x2b3140, rough: 0.95, metal: 0 }, skin = { color: 0xb98662, rough: 0.8, metal: 0 }, hair = { color: 0x1e1713, rough: 0.9, metal: 0 };
    b.add(loft([{ x: -0.11, y0: 0.84, y1: 1.42, w0: 0.14, w1: 0.17, r: 0.08 }, { x: 0.11, y0: 0.84, y1: 1.42, w0: 0.14, w1: 0.17, r: 0.08 }], 2), cloth);
    b.both(tube([0, 0.88, 0.08], [0.09, 0.04, 0.08], 0.065, 6), dark).both(tube([0, 1.36, 0.2], [0.05, 0.86, 0.22], 0.04, 5), cloth);
    b.add(new THREE.SphereGeometry(0.115, 10, 8).translate(0.01, 1.58, 0), skin).add(new THREE.SphereGeometry(0.12, 10, 6, 0, Math.PI * 2, 0, Math.PI * 0.55).translate(-0.015, 1.6, 0), hair);
    return b;
  },
};

const cache = new Map();
export const propGeometry = (kind) => {
  if (!cache.has(kind)) cache.set(kind, MODELS[kind]().build());
  return cache.get(kind);
};

// Copies of one model. `list` holds {x, y, z, yaw, size, tint} in world axes.
export function scatter(kind, list, { shadow = true } = {}) {
  const mesh = new THREE.InstancedMesh(propGeometry(kind), propMaterial(), Math.max(1, list.length));
  mesh.count = list.length;
  const m = new THREE.Matrix4(), q = new THREE.Quaternion(), up = new THREE.Vector3(0, 1, 0), c = new THREE.Color();
  list.forEach((o, i) => {
    m.compose(new THREE.Vector3(o.x, o.z ?? 0, -o.y), q.setFromAxisAngle(up, o.yaw ?? 0), new THREE.Vector3().setScalar(o.size ?? 1));
    mesh.setMatrixAt(i, m);
    mesh.setColorAt(i, c.set(o.tint ?? 0xffffff));
  });
  mesh.castShadow = shadow;
  mesh.receiveShadow = true;
  mesh.computeBoundingSphere();
  return mesh;
}
