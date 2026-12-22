// The place around the roads: buildings, trees, lamps, portals, landmarks, people.
import * as THREE from '../vendor/three/three.module.js';
import { KERB, PAVEMENT, buildPaint, buildSurfaces, surfaceMaterial } from './surfaces.js';
import { glow, scatter } from './props.js';
import { box, slab, tube, Builder } from './kit.js';
import { propMaterial } from './props.js';
import { Plan, buildingGeometry, fit, placeShelters, plantTrees } from './osmcity.js';

export function randomFrom(seed) {                      // small seeded generator, so a scenario always looks the same
  let a = seed >>> 0;
  return () => { a = (a + 0x6d2b79f5) >>> 0; let t = Math.imul(a ^ (a >>> 15), 1 | a); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
}
const seedOf = (s) => [...s].reduce((h, c) => (Math.imul(h, 31) + c.charCodeAt(0)) | 0, 7);

const OPEN_ROAD = new Set(['highway']);
export const isTown = (id) => !OPEN_ROAD.has(id);

// ------------------------------------------------------------- buildings ----

const WALLS = [0xb3a998, 0xa39990, 0xc9c3b8, 0x8a5f4e, 0x94705d, 0xd2cec5, 0x7f868c, 0xb0b5b7, 0xb9a386, 0x99a39b];

// `poly`: walls of any outline, measured by aWall, instead of stretched boxes.
function facadeMaterial(poly = false) {
  const m = new THREE.MeshStandardMaterial({ roughness: 1, metalness: 1, vertexColors: poly, defines: poly ? { POLY: 1 } : {}, shadowSide: poly ? THREE.DoubleSide : null });
  m.onBeforeCompile = (sh) => {
    Object.assign(sh.uniforms, glow);
    sh.vertexShader = sh.vertexShader
      .replace('#include <common>', '#include <common>\nattribute vec3 aSize; attribute vec3 aWall; attribute vec4 aLook; varying vec3 vM; varying vec3 vSize; varying vec4 vLook; varying vec3 vSide;')
      .replace('#include <begin_vertex>', `#include <begin_vertex>
        vLook = aLook; vSide = normal;
        #ifdef POLY
          vM = normal.y > 0.5 ? position : aWall; vSize = vec3(aWall.z);
        #else
          vM = (position + vec3(0.5, 0.0, 0.5)) * aSize; vSize = aSize;
        #endif`);
    sh.fragmentShader = sh.fragmentShader
      .replace('#include <common>', /* glsl */`#include <common>
        uniform float uNight; varying vec3 vM; varying vec3 vSize; varying vec4 vLook; varying vec3 vSide;
        float gRough, gMetal; vec3 gGlow;
        float h2(vec2 p) { p = fract(p * vec2(123.34, 456.21)); p += dot(p, p + 45.32); return fract(p.x * p.y); }`)
      .replace('#include <color_fragment>', /* glsl */`#include <color_fragment>
        {
          vec3 wall = diffuseColor.rgb; gRough = 0.9; gMetal = 0.0; gGlow = vec3(0.0);
          float seed = vLook.x, glassy = vLook.y;
          if (vLook.w > 0.5) wall = mix(wall, vec3(0.55), 0.25);          // ledges
          else if (vSide.y > 0.5) {
            // Roof: gravel, with a parapet round it.
            #ifdef POLY
              vec2 e = vec2(9.0);
            #else
              vec2 e = min(vM.xz, vSize.xz - vM.xz);
            #endif
            wall = min(e.x, e.y) < 0.45 ? wall * 0.95 : vec3(0.27, 0.27, 0.275) * (0.94 + 0.08 * h2(floor(vM.xz * 0.4)) + 0.05 * h2(floor(vM.xz * 6.0)));
          } else {
            #ifdef POLY
              float along = vM.x, len = vSize.x, y = vM.y + vLook.z;
            #else
              float along = abs(vSide.x) > 0.5 ? vM.z : vM.x, len = abs(vSide.x) > 0.5 ? vSize.z : vSize.x, y = vM.y + vLook.z;
            #endif
            float shop = vLook.z < 0.1 ? 1.0 : 0.0, base = 4.2 * shop, floorH = mix(3.3, 3.7, step(0.5, glassy));
            float bays = max(1.0, floor(len / mix(2.7, 1.55, step(0.5, glassy)))), bw = len / bays, u = along / bw, col = floor(u), fu = fract(u);
            float aa = fwidth(u) + 0.001;
            if (shop > 0.5 && y < base) {
              // Shop fronts under a fascia.
              float bay = floor(along / 5.2), fx = fract(along / 5.2);
              float hue = h2(vec2(bay, seed * 91.0));
              vec3 sign_ = hue < 0.2 ? vec3(0.45, 0.10, 0.08) : hue < 0.4 ? vec3(0.09, 0.22, 0.34) : hue < 0.6 ? vec3(0.10, 0.27, 0.19) : hue < 0.8 ? vec3(0.62, 0.42, 0.12) : vec3(0.55, 0.53, 0.49);
              bool pane = fx > 0.06 && fx < 0.94 && y > 0.5 && y < 2.9;
              if (y > 3.1 && y < 3.85 && fx > 0.03 && fx < 0.97) { wall = sign_; gGlow = sign_ * 1.7 * uNight * step(0.25, h2(vec2(bay, seed))); }
              else if (pane) { wall = vec3(0.05, 0.06, 0.07); gRough = 0.08; gMetal = 0.4; gGlow = vec3(1.0, 0.8, 0.52) * 0.75 * uNight * step(0.3, h2(vec2(bay, seed + 2.0))) * (0.6 + 0.5 * h2(floor(vec2(along * 1.5, y * 2.0)))); }
              else wall *= 0.8;
            } else {
              float v = (y - base) / floorH, row = floor(v), fv = fract(v);
              vec2 lo = mix(vec2(0.2, 0.24), vec2(0.045, 0.10), glassy), hi = mix(vec2(0.8, 0.82), vec2(0.955, 0.97), glassy);
              float in_ = smoothstep(lo.x - aa, lo.x + aa, fu) * smoothstep(hi.x + aa, hi.x - aa, fu) * smoothstep(lo.y - fwidth(v), lo.y + fwidth(v), fv) * smoothstep(hi.y + fwidth(v), hi.y - fwidth(v), fv);
              float r = h2(vec2(col + seed * 57.0 + vSide.x * 13.0 + vSide.z * 29.0, row));
              vec3 glass = mix(vec3(0.05, 0.075, 0.09), vec3(0.10, 0.16, 0.20), r * 0.6 + 0.2 * glassy);
              // Blinds drawn to a different height in each window.
              if (glassy < 0.5 && fv > 0.82 - 0.5 * h2(vec2(row, col + seed)) * step(0.6, r)) glass = vec3(0.42, 0.40, 0.36);
              wall *= 1.0 - 0.10 * step(0.94, fv) + 0.05 * step(fv, 0.05);
              if (glassy < 0.5) wall *= 1.0 - 0.25 * smoothstep(lo.y, lo.y - 0.06, fv) * step(lo.x, fu) * step(fu, hi.x) * step(lo.y - 0.07, fv);
              wall = mix(wall, glass, in_); gRough = mix(0.9, 0.07, in_); gMetal = mix(0.0, 0.55, in_);
              float on = step(1.0 - 0.42 * uNight, h2(vec2(col * 3.1 + seed * 17.0, row * 1.7 + vSide.z)));
              gGlow = mix(vec3(1.0, 0.72, 0.40), vec3(0.75, 0.86, 1.0), step(0.75, r)) * in_ * on * uNight * (0.35 + 0.65 * r);
            }
          }
          diffuseColor.rgb = wall;
        }`)
      .replace('#include <roughnessmap_fragment>', 'float roughnessFactor = gRough;')
      .replace('#include <metalnessmap_fragment>', 'float metalnessFactor = gMetal;')
      .replace('#include <emissivemap_fragment>', 'totalEmissiveRadiance += gGlow;');
  };
  m.customProgramCacheKey = () => 'facade' + poly;
  return m;
}

// `blocks`: {x, y, yaw, w (along yaw), d, h, y0, color, seed, glassy}
function buildingMesh(blocks) {
  const g = new THREE.BoxGeometry(1, 1, 1).translate(0, 0.5, 0), n = blocks.length;
  const size = new Float32Array(n * 3), look = new Float32Array(n * 4);
  const mesh = new THREE.InstancedMesh(g, facadeMaterial(), Math.max(1, n));
  const m = new THREE.Matrix4(), q = new THREE.Quaternion(), up = new THREE.Vector3(0, 1, 0), c = new THREE.Color();
  blocks.forEach((b, i) => {
    m.compose(new THREE.Vector3(b.x, b.y0, -b.y), q.setFromAxisAngle(up, b.yaw), new THREE.Vector3(b.w, b.h, b.d));
    mesh.setMatrixAt(i, m);
    mesh.setColorAt(i, c.set(b.color));
    size.set([b.w, b.h, b.d], i * 3);
    look.set([b.seed, b.glassy, b.floor0 ?? 0, 0], i * 4);
  });
  g.setAttribute('aSize', new THREE.InstancedBufferAttribute(size, 3));
  g.setAttribute('aLook', new THREE.InstancedBufferAttribute(look, 4));
  mesh.count = n;
  mesh.castShadow = mesh.receiveShadow = true;
  mesh.computeBoundingSphere();
  return mesh;
}

// Tops: air conditioning, stair heads, water tanks.
function roofClutter(blocks, rnd, [cx, cy]) {
  const b = new Builder();
  const metal = { color: 0xa7adb1, rough: 0.6, metal: 0.4 }, dark = { color: 0x4b5054, rough: 0.8, metal: 0.1 }, tank = { color: 0x7d8890, rough: 0.5, metal: 0.5 };
  for (const o of blocks) {
    if (!o.top || o.h + o.y0 < 6) continue;
    const c = Math.cos(o.yaw), s = Math.sin(o.yaw), y = o.y0 + o.h;
    const at = (u, v) => [o.x + c * u + s * v, y, -(o.y + s * u - c * v)];
    const place = (g, u, v) => { const p = at(u, v); return g.rotateY(o.yaw).translate(p[0], p[1], p[2]); };
    const spot = () => [(rnd() - 0.5) * (o.w - 4), (rnd() - 0.5) * (o.d - 4)];
    b.add(place(box(3, 2.4, 2.6, 0, 1.2, 0), ...spot()), { color: o.color, rough: 0.9, metal: 0 });
    if (Math.hypot(o.x - cx, o.y - cy) > 330) continue;                       // only the outline shows from here
    for (let k = 0; k < 2 + rnd() * 3; k++) {
      const [u, v] = spot();
      b.add(place(box(1.7, 0.9, 1.1, 0, 0.6, 0), u, v), metal).add(place(new THREE.CylinderGeometry(0.36, 0.36, 0.08, 7).translate(0, 1.08, 0), u, v), dark);
    }
    if (rnd() < 0.4) { const [u, v] = spot(); b.add(place(new THREE.CylinderGeometry(1.0, 1.0, 1.9, 10).translate(0, 1.6, 0), u, v), tank).add(place(new THREE.ConeGeometry(1.1, 0.5, 10).translate(0, 2.8, 0), u, v), dark); }
    if (o.h > 30 && rnd() < 0.6) b.add(place(tube([0, 0, 0], [0, 9, 0], 0.07), 0, 0), dark);
  }
  if (!b.parts.length) return new THREE.Group();
  return new THREE.Mesh(b.build(), propMaterial());         // too small and too high up for their shadows to be missed
}

function placeBuildings(map, field, rnd, { tall }) {
  const blocks = [], taken = [];
  const clear = (x, y, yaw, w, d, gap) => {
    const c = Math.cos(yaw), s = Math.sin(yaw);
    for (let u = -1; u <= 1; u += 0.5) for (let v = -1; v <= 1; v += 0.5) {
      const px = x + c * u * w / 2 + s * v * d / 2, py = y + s * u * w / 2 - c * v * d / 2;
      if (field.sample(px, py) < gap) return false;
    }
    const r = Math.hypot(w, d) / 2;
    return taken.every((t) => {
      if (Math.hypot(t.x - x, t.y - y) > r + t.r) return true;
      const cu = Math.cos(t.yaw), su = Math.sin(t.yaw), dx = x - t.x, dy = y - t.y;       // same or right-angled headings
      const turned = Math.abs(Math.cos(yaw - t.yaw)) < 0.7, a = turned ? d : w, b = turned ? w : d;
      return Math.abs(dx * cu + dy * su) > (a + t.w) / 2 + 1.5 || Math.abs(dx * su - dy * cu) > (b + t.d) / 2 + 1.5;
    });
  };
  // Nothing may stand between a bookmarked camera and what it looks at.
  const sight = Object.values(map.world.views);
  const allowed = (x, y, w, d) => {
    let most = Infinity;
    for (const [ex, ey, ez, tx, ty, tz] of sight) for (let k = 0; k <= 20; k++) {
      const t = k / 20, r = Math.hypot(w, d) / 2 + 3 + 14 * t;            // the view widens with distance
      if (Math.hypot(ex + (tx - ex) * t - x, ey + (ty - ey) * t - y) < r) most = Math.min(most, ez + (tz - ez) * t - 3 - 6 * t);
    }
    return most;
  };
  // And towards the edges of the picture they stay low enough to see the streets behind.
  const modest = (x, y) => Math.min(...sight.map(([ex, ey, ez, tx, ty, tz]) => {
    const L = Math.hypot(tx - ex, ty - ey), ux = (tx - ex) / L, uy = (ty - ey) / L, along = (x - ex) * ux + (y - ey) * uy;
    if (along < 0 || along > L * 1.15 || Math.abs((x - ex) * uy - (y - ey) * ux) > 14 + along * 0.7) return Infinity;
    return Math.max(8, ez + (tz - ez) * along / L - 4 - along * 0.3);
  }));
  const put = (x, y, yaw, w, d, h) => {
    const most = allowed(x, y, w, d), cap = modest(x, y);
    if (h > cap) h = 4.2 + Math.round((cap - 4.2) / 3.3) * 3.3;
    if (h > most) h = 4.2 + Math.floor((most - 4.2) / 3.3) * 3.3;
    if (h < 7) return;
    taken.push({ x, y, yaw, w, d, r: Math.hypot(w, d) / 2 });
    const color = WALLS[Math.floor(rnd() * WALLS.length)], seed = rnd(), glassy = h > 26 && rnd() < 0.55 ? 1 : 0;
    const tint = glassy ? 0x8b969c : color;
    if (h > 24) {
      const base = 7.5 + Math.floor(rnd() * 2) * 3.7, k = 0.62 + rnd() * 0.2;
      blocks.push({ x, y, yaw, w, d, h: base, y0: 0.1, color, seed, glassy: 0, top: false });
      blocks.push({ x, y, yaw, w: w * k, d: d * k, h: h - base, y0: 0.1 + base, floor0: base, color: tint, seed: rnd(), glassy, top: h < 40 });
      if (h > 40) blocks.push({ x, y, yaw, w: w * k * 0.7, d: d * k * 0.7, h: 7.4, y0: h + 0.1, floor0: h, color: tint, seed: rnd(), glassy, top: true });
    } else {
      blocks.push({ x, y, yaw, w, d, h, y0: 0.1, color, seed, glassy, top: true });
    }
  };
  for (const [back, scale] of [[2, 1], [28, 1], [60, 2]])
    for (const r of map.streets) {
      if (Math.abs(r.at(0).yaw - r.at(r.e.len).yaw) > 0.05) continue;
      let s = -4;
      while (s < r.e.len + 4) {
        const w = 13 + rnd() * 13, d = 13 + rnd() * 9;
        const p = r.at(s + w / 2, r.half + PAVEMENT + back + d / 2);
        if (clear(p.x, p.y, p.yaw, w, d, PAVEMENT + 0.8)) {
          const h = Math.min(tall, back < 5 ? 6.5 + rnd() * 6.5 : (9 + rnd() * rnd() * 24) * scale);
          put(p.x, p.y, p.yaw, w, d, 4.2 + Math.round(h / 3.3) * 3.3);
          s += w + (rnd() < 0.2 ? 7 : 2);
        } else s += 5;
      }
    }
  // A skyline in the haze.
  const cx = (map.world.bounds[0] + map.world.bounds[2]) / 2, cy = (map.world.bounds[1] + map.world.bounds[3]) / 2;
  const hub = [cx + 170, cy + 260];                               // where the towers are
  for (let i = -9; i <= 9; i++) for (let j = -9; j <= 9; j++) for (const [u, v] of [[-1, -1], [1, -1], [-1, 1], [1, 1]]) {
    const x = (i + 0.5) * 95 + u * 20, y = (j + 0.5) * 95 + v * 20, w = 22 + rnd() * 13, d = 22 + rnd() * 13, away = Math.hypot(x - hub[0], y - hub[1]);
    const h = 8 + rnd() * 14 + rnd() * rnd() * 110 * Math.exp(-((away / 330) ** 2));
    if (rnd() < 0.82 && Math.hypot(x - cx, y - cy) < 830 && clear(x, y, 0, w, d, 30)) put(x, y, 0, w, d, 4.2 + Math.round(h / 3.3) * 3.3);
  }
  return blocks;
}

// --------------------------------------------------------------- portals ----

// Roads leave the scene through short tunnels, so nothing appears out of thin air.
function buildPortals(map, { town }) {
  const ends = [];
  for (const r of map.streets) {
    if (r.e.start < 0) ends.push({ p: r.at(0), out: r.at(0).yaw + Math.PI, r });
    if (r.e.end < 0) ends.push({ p: r.at(r.e.len), out: r.at(r.e.len).yaw, r });
  }
  const group = new THREE.Group(), done = new Set(), b = new Builder(), shade = [], mounds = [];
  const wall = { color: 0x97938b, rough: 0.92, metal: 0 }, trim = { color: 0xc3bfb5, rough: 0.85, metal: 0 }, inner = { color: 0x16171a, rough: 1, metal: 0 };
  for (const a of ends) {
    if (done.has(a)) continue;
    const c = Math.cos(a.out), s = Math.sin(a.out);
    const mates = ends.filter((e) => !done.has(e) && Math.cos(e.out - a.out) > 0.9 && Math.hypot(e.p.x - a.p.x, e.p.y - a.p.y) < 26);
    mates.forEach((e) => done.add(e));
    const side = mates.map((e) => [(e.p.x - a.p.x) * -s + (e.p.y - a.p.y) * c, e.r.half]);
    const lo = Math.min(...side.map(([m, h]) => m - h)) - (town ? 0.7 : 3.1), hi = Math.max(...side.map(([m, h]) => m + h)) + (town ? 0.7 : 3.1);
    const mid = (lo + hi) / 2, w = hi - lo, D = 14.5, H = 5.4;
    const put = (g) => g.rotateY(a.out).translate(a.p.x - s * mid, a.p.z, -(a.p.y + c * mid));
    // Local axes: +x outwards, the mouth at -D.
    for (const z of [-w / 2 - 0.5, w / 2 + 0.5]) b.add(put(box(D, H, 1, -D / 2, H / 2, z)), wall);
    b.add(put(box(D, 1.1, w + 2, -D / 2, H + 0.55, 0)), wall);
    b.add(put(slab(0.5, 1.5, w + 3, -D - 0.1, H + 0.75, 0)), trim);
    for (const z of [-w / 2 - 0.55, w / 2 + 0.55]) b.add(put(slab(0.5, H, 1.3, -D - 0.1, H / 2, z)), trim);
    b.add(put(box(0.2, H, w, 0, H / 2, 0)), inner);
    for (const z of [-w / 2 - 0.02, w / 2 + 0.02]) b.add(put(box(D - 0.6, H, 0.06, -D / 2, H / 2, z)), inner);
    for (let k = -1; k <= 1; k++) b.add(put(box(0.12, 0.18, 0.7, -D - 0.38, H + 0.75, k * w * 0.3)), { color: 0xffb040, rough: 0.3, metal: 0, lamp: 7 });
    for (let k = 0; k < 6; k++) shade.push(put(new THREE.PlaneGeometry(w, H).rotateY(-Math.PI / 2).translate(-D + 1.2 + k * 2.1, H / 2, 0)));
    mounds.push({ x: a.p.x + c * 3 - s * mid, y: a.p.y + s * 3 + c * mid, z: a.p.z, w: w + 26, yaw: a.out });
  }
  const mesh = new THREE.Mesh(b.build(), propMaterial());
  mesh.castShadow = mesh.receiveShadow = true;
  group.add(mesh);
  const dark = new THREE.MeshBasicMaterial({ color: 0x050608, transparent: true, opacity: 0.4, depthWrite: false, fog: false });
  for (const g of shade) { const m = new THREE.Mesh(g, dark); m.renderOrder = 4; group.add(m); }
  // A green bank over the tunnel.
  for (const m of mounds) {
    const g = new THREE.SphereGeometry(1, 26, 12, 0, Math.PI * 2, 0, Math.PI / 2).scale(19, 11.5, m.w / 2).rotateY(m.yaw).translate(0, -1.4, 0);
    const p = g.attributes.position, c = Math.cos(m.yaw), s = Math.sin(m.yaw);
    for (let i = 0; i < p.count; i++) {
      const fwd = p.getX(i) * c - p.getZ(i) * s;                 // nothing in front of the tunnel mouth, nothing below its roof
      if (fwd < -15) { const cut = fwd + 15; p.setX(i, p.getX(i) - c * cut); p.setZ(i, p.getZ(i) + s * cut); }
    }
    g.setAttribute('aEdge', new THREE.BufferAttribute(new Float32Array(p.count).fill(99), 1));
    g.computeVertexNormals();
    const hill = new THREE.Mesh(g, surfaceMaterial('bank', 'float g_ = fbm(at * 0.5 + vAt.y); c = mix(vec3(0.10, 0.17, 0.05), vec3(0.20, 0.26, 0.09), g_); rough = 0.95;', { side: THREE.DoubleSide }));
    hill.position.set(m.x + Math.cos(m.yaw) * 5.2, m.z, -(m.y + Math.sin(m.yaw) * 5.2));
    hill.castShadow = hill.receiveShadow = true;
    group.add(hill);
  }
  return group;
}

// ------------------------------------------------------------- landmarks ----

function plaza(prop) {
  const g = new THREE.Group(), R = prop.size, b = new Builder();
  const stone = { color: 0xb9b2a4, rough: 0.85, metal: 0 }, pale = { color: 0xd6d0c4, rough: 0.7, metal: 0 }, bronze = { color: 0x6f5a35, rough: 0.35, metal: 0.8 };
  const disc = (r, h, y, c) => b.add(new THREE.CylinderGeometry(r, r, h, 64).translate(0, y + h / 2, 0), c);
  disc(R * 0.55, 0.1, KERB, stone); disc(R * 0.40, 0.45, KERB, pale);
  b.add(new THREE.TorusGeometry(R * 0.39, 0.22, 8, 64).rotateX(Math.PI / 2).translate(0, 0.72, 0), pale);
  disc(2.6, 1.6, 0.2, stone); disc(1.9, 1.2, 1.8, pale);
  b.add(new THREE.CylinderGeometry(0.85, 1.15, 13, 24).translate(0, 9.5, 0), pale);
  disc(1.5, 0.5, 16, stone);
  b.add(new THREE.SphereGeometry(1.25, 20, 14).translate(0, 17.7, 0), bronze).add(new THREE.TorusGeometry(1.9, 0.09, 8, 40).rotateX(1.2).translate(0, 17.7, 0), bronze).add(new THREE.TorusGeometry(1.9, 0.09, 8, 40).rotateX(-0.6).rotateZ(0.8).translate(0, 17.7, 0), bronze);
  for (let k = 0; k < 8; k++) { const a = (k / 8) * Math.PI * 2; b.add(tube([Math.cos(a) * R * 0.3, 0.6, Math.sin(a) * R * 0.3], [Math.cos(a) * R * 0.24, 2.2, Math.sin(a) * R * 0.24], 0.05), { color: 0xcfe8f5, rough: 0.1, metal: 0.1, lamp: 7 }); }
  const mesh = new THREE.Mesh(b.build(), propMaterial());
  mesh.castShadow = mesh.receiveShadow = true;
  const water = new THREE.Mesh(new THREE.CircleGeometry(R * 0.385, 64).rotateX(-Math.PI / 2).translate(0, 0.66, 0), new THREE.MeshStandardMaterial({ color: 0x1d4a57, roughness: 0.05, metalness: 0.5 }));
  g.add(mesh, water);
  g.position.set(prop.x, prop.z, -prop.y);
  return g;
}

// A ring of low hills that closes the view in open country.
function hills() {
  const around = 160, v = [], index = [], rows = [[1000, 0], [1200, 0.45], [1450, 1], [1800, 0.7], [2300, 0]];
  for (const [r, k] of rows) for (let i = 0; i <= around; i++) {
    const a = (i / around) * Math.PI * 2, h = 34 + 20 * Math.sin(3 * a + 1) + 15 * Math.sin(7 * a + r * 0.002) + 9 * Math.sin(17 * a + 2);
    v.push(Math.cos(a) * r, h * k - 0.5, Math.sin(a) * r);
  }
  for (let j = 0; j + 1 < rows.length; j++) for (let i = 0; i < around; i++) { const p = j * (around + 1) + i, q = p + around + 1; index.push(p, p + 1, q, p + 1, q + 1, q); }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(v, 3));
  g.setAttribute('aEdge', new THREE.BufferAttribute(new Float32Array(v.length / 3).fill(99), 1));
  g.setIndex(index);
  g.computeVertexNormals();
  return new THREE.Mesh(g, surfaceMaterial('hills', 'c = mix(vec3(0.075, 0.12, 0.045), vec3(0.19, 0.22, 0.08), fbm(at * 0.012)); rough = 1.0;', { side: THREE.DoubleSide }));
}

// W-beam rails and the concrete divider of an open road.
function openRoad(map) {
  const g = new THREE.Group(), posts = [], b = new Builder();
  const steel = { color: 0xaab1b6, rough: 0.4, metal: 0.75 }, concrete = { color: 0xaaa79f, rough: 0.9, metal: 0 };
  const run = (r, d, section, surface) => {
    const n = Math.ceil(r.e.len / 4), v = [];
    for (let i = 0; i < n; i++) {
      const p = r.at(r.e.len * i / n, d), q = r.at(r.e.len * (i + 1) / n, d), sx = Math.sin(p.yaw), sy = -Math.cos(p.yaw);
      const at = (o, [across, up]) => [o.x + sx * across, o.z + up, -(o.y + sy * across)];
      for (let k = 0; k + 1 < section.length; k++) {
        const [a, c] = [section[k], section[k + 1]], t = [at(p, a), at(q, a), at(q, c), at(p, a), at(q, c), at(p, c)];
        v.push(...t.flat(), ...[t[0], t[2], t[1], t[3], t[5], t[4]].flat());
      }
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(v, 3));
    geo.computeVertexNormals();
    b.add(geo, surface);
  };
  for (const r of map.streets) {
    run(r, r.half + 2.2, [[0, 0.42], [-0.08, 0.5], [0, 0.58], [-0.08, 0.66], [0, 0.74]], steel);
    for (let s = 2; s < r.e.len; s += 4) { const p = r.at(s, r.half + 2.28); posts.push({ ...p }); }
    const gap = map.gap.get(r.e.id);
    if (gap && r.e.id < gap.other) run(r, -r.half - gap.gap / 2, [[-0.32, 0], [-0.3, 0.12], [-0.12, 0.32], [-0.09, 0.95], [0.09, 0.95], [0.12, 0.32], [0.3, 0.12], [0.32, 0]], concrete);
  }
  const m = new THREE.Mesh(b.build(), propMaterial());
  m.castShadow = m.receiveShadow = true;
  g.add(m, scatter('railPost', posts), hills());
  return g;
}

// ------------------------------------------------------------------ city ----

export class City {
  constructor(map, { quality = 1 } = {}) {
    const { world } = map, { real } = map, town = isTown(world.id), rnd = randomFrom(seedOf(world.id));
    this.group = new THREE.Group();
    this.town = town;
    const field = this.field = map.distanceField(town ? 45 : 70, 1, real ? 10 : town ? 26 : 40), depth = (x, y) => field.sample(x, y);
    this.map = map;
    this.group.add(buildSurfaces(map, field, { town }));
    this.repaint();
    if (!real) this.group.add(buildPortals(map, { town }));
    const homes = real ? (world.place.buildings ?? []).map((b) => fit(b, depth, world.place.radius)).filter(Boolean) : [];
    const plan = this.plan = real ? new Plan(world.place, homes) : null, roofed = (p) => plan?.at(p.x, p.y)[0], over = map.side < 0 ? Math.PI : 0;

    const lamps = [], trees = [], shrubs = [], benches = [], shelters = [], bollards = [];
    const openEnd = (r, s) => (r.e.start < 0 && s < 20) || (r.e.end < 0 && s > r.e.len - 20);
    const nearStop = (r, s, m) => (map.bays.get(r.e.id) ?? []).some((b) => s > b.bay0 - 10 - m && s < b.bay1 + 10 + m);
    const nearWalk = (p) => world.crosswalks.some((c) => Math.hypot((c.a[0] + c.b[0]) / 2 - p.x, (c.a[1] + c.b[1]) / 2 - p.y) < 17);
    for (const r of map.streets) {
      const every = town ? 27 : 40;
      for (let s = 11 + (r.e.id % 2) * 6; s < r.e.len - 4; s += every) {
        if (openEnd(r, s)) continue;
        const p = r.at(s, map.right(r, s) + (town ? 0.65 : 2.9));
        if (field.sample(p.x, p.y) < 0.3 || roofed(p) || real && lamps.some((l) => Math.hypot(l.x - p.x, l.y - p.y) < 15)) continue;
        lamps.push({ ...p, yaw: p.yaw + over, z: p.z + (town ? KERB : 0), out: r.at(s, map.right(r, s) - 2.6) });
      }
      if (!town) continue;
      for (let s = 9; s < r.e.len - 8; s += 9 + rnd() * 5) {
        const p = r.at(s, map.right(r, s) + 2.75);
        if (openEnd(r, s) || nearStop(r, s, 0) || nearWalk(p) || field.sample(p.x, p.y) < 1.8 || lamps.some((l) => Math.hypot(l.x - p.x, l.y - p.y) < 3) || real && (rnd() < 0.55 || roofed(p) || trees.some((l) => Math.hypot(l.x - p.x, l.y - p.y) < 5))) continue;
        (rnd() < 0.86 ? trees : benches).push({ ...p, z: KERB, yaw: p.yaw + (rnd() < 0.86 ? rnd() * 6 : 0), size: 0.75 + rnd() * 0.5 });
      }
      const gap = map.gap.get(r.e.id);
      if (gap && gap.gap >= 1.5 && r.e.id < gap.other)
        for (let s = 3; s < r.e.len - 3; s += gap.gap > 2 ? 3.2 : 4.5) { const p = r.at(s, -r.half - gap.gap / 2); if (!openEnd(r, s) && !nearWalk(p)) shrubs.push({ ...p, z: KERB, yaw: rnd() * 6, size: Math.min(1, gap.gap / 2.6) * (0.8 + rnd() * 0.5) }); }
    }
    if (real) shelters.push(...placeShelters(map, plan, depth, world.place.controls));
    else for (const b of world.busStops) {
      const r = map.ribbons[b.edge], p = r.at(b.s - 3, r.half + b.bayWidth + 1.75);
      shelters.push({ ...p, z: KERB });
    }
    for (const c of world.crosswalks) for (const e of [c.a, c.b]) for (const k of [-2.6, 2.6]) {
      const L = Math.hypot(c.b[0] - c.a[0], c.b[1] - c.a[1]), ux = (c.b[0] - c.a[0]) / L, uy = (c.b[1] - c.a[1]) / L, q = e === c.a ? 0.6 : -0.6;
      bollards.push({ x: e[0] - uy * k + ux * q, y: e[1] + ux * k + uy * q, z: KERB });
    }

    // Trees at random in the open, thickest away from the road.
    const [x0, y0, x1, y1] = world.bounds, M = town ? 40 : 140, wild = town ? 420 : 900;
    const blocks = town && !real ? placeBuildings(map, field, rnd, { tall: 90 }) : [];
    const inside = (x, y) => blocks.some((b) => { const c = Math.cos(b.yaw), s = Math.sin(b.yaw), dx = x - b.x, dy = y - b.y; return Math.abs(dx * c + dy * s) < b.w / 2 + 2 && Math.abs(dx * s - dy * c) < b.d / 2 + 2; });
    // Room for the bookmarked views, as for the buildings.
    const views = Object.values(world.views), hides = (x, y) => views.some(([ex, ey, ez, tx, ty]) => {
      for (let k = 0; k <= 12; k++) { const t = k / 12; if (ez * (1 - t) < 9 + 12 * t && Math.hypot(ex + (tx - ex) * t - x, ey + (ty - ey) * t - y) < 5 + 8 * t) return true; }
      return false;
    });
    if (real) trees.push(...plantTrees(plan, depth, rnd, world.place.radius));
    else for (let k = 0; k < wild; k++) {
      let x = x0 - M + rnd() * (x1 - x0 + 2 * M), y = y0 - M + rnd() * (y1 - y0 + 2 * M);
      if (!town && k % 3) {                                // most country trees stand in the hedges between the fields
        const col = Math.floor(x / 210), shift = 0.37 * col * 140;
        if (k % 3 === 1) x = 210 * Math.round(x / 210); else y = 140 * Math.round((y + shift) / 140) - shift;
      }
      const f = field.sample(x, y);
      if (f < (town ? PAVEMENT + 2 : 9) || inside(x, y) || hides(x, y) || this.portalNear(map, x, y)) continue;
      trees.push({ x, y, z: town ? KERB : 0, yaw: rnd() * 6, size: 0.8 + rnd() * 0.8 });
    }
    this.houses = new THREE.Group();
    if (blocks.length) this.houses.add(buildingMesh(blocks), roofClutter(blocks, rnd, [(x0 + x1) / 2, (y0 + y1) / 2]));
    if (homes.length) {
      const m = new THREE.Mesh(buildingGeometry(homes), facadeMaterial(true));
      m.castShadow = m.receiveShadow = true;
      this.houses.add(m);
    }
    this.group.add(this.houses);
    this.blocks = real ? homes : blocks;

    const palms = world.id === 'boulevard', kinds = palms ? ['palm', 'tree'] : town ? ['tree', 'poplar'] : ['poplar', 'tree'];
    this.group.add(scatter(kinds[0], trees.filter((_, i) => i % 3)), scatter(kinds[1], trees.filter((_, i) => !(i % 3))));
    this.group.add(scatter('shrub', shrubs), scatter('lamp', lamps), scatter('bench', benches), scatter('shelter', shelters), scatter('bollard', bollards));
    this.group.add(this.lampPools(lamps));
    if (!town) this.group.add(openRoad(map));
    for (const p of world.props) {
      if (p.kind === 'plaza') {
        this.group.add(plaza(p));
        const beds = [];
        for (let k = 0; k < 40; k++) { const a = (k / 40) * Math.PI * 2; beds.push({ x: p.x + Math.cos(a) * p.size * 0.82, y: p.y + Math.sin(a) * p.size * 0.82, z: KERB, yaw: a * 3, size: 1 }); }
        for (let k = 0; k < 8; k++) { const a = ((k + 0.5) / 8) * Math.PI * 2; beds.push({ x: p.x + Math.cos(a) * p.size * 0.68, y: p.y + Math.sin(a) * p.size * 0.68, z: KERB, yaw: a, size: 1.5 }); }
        this.group.add(scatter('shrub', beds));
      }
      if (p.kind === 'works_sign') this.group.add(scatter('worksSign', [{ ...p, size: 1 }]));
      if (p.kind === 'arrow_board') this.group.add(scatter('arrowBoard', [{ ...p, size: 1 }]));
    }
    this.people = new People(map, field, rnd, town, quality);
    this.group.add(this.people.mesh);
  }

  // Lamps, trees and benches step aside where a lay-by is let into the pavement.
  clearBays(bays) {
    const m = new THREE.Matrix4(), none = new THREE.Matrix4().makeScale(0, 0, 0), p = new THREE.Vector3();
    const taken = (x, y) => bays.some((b) => { const q = b.ribbon.project(x, y); return q.s > b.s0 - 1 && q.s < b.s1 + 1 && q.d > b.ribbon.half - 0.5 && q.d < b.ribbon.half + b.width + 0.5; });
    this.group.traverse((o) => {
      if (!o.isInstancedMesh || o === this.people.mesh || this.houses.children.includes(o)) return;
      const own = o.userData.placed ??= o.instanceMatrix.array.slice();
      for (let i = 0; i < o.count; i++) {
        m.fromArray(own, i * 16);
        p.setFromMatrixPosition(m);
        o.setMatrixAt(i, bays.length && taken(p.x, -p.z) ? none : m);
      }
      o.instanceMatrix.needsUpdate = true;
    });
    this.people.bays = bays;
  }

  // Lines and arrows; done again when a road is changed.
  repaint() {
    const { map, field, town } = this;
    if (this.paint) { this.group.remove(this.paint); this.paint.geometry.dispose(); }
    this.paint = buildPaint(map, field, { town });
    this.group.add(this.paint);
  }

  // Buildings: 'solid', 'glass' to see the streets behind them, or 'hidden'.
  showBuildings(how) {
    this.houses.visible = how !== 'hidden';
    const [shell, ...tops] = this.houses.children;
    if (!shell?.material) return;
    for (const t of tops) t.visible = how === 'solid';
    const m = shell.material, glass = how === 'glass';
    if (m.transparent !== glass) { m.transparent = glass; m.depthWrite = !glass; m.needsUpdate = true; }
    m.opacity = glass ? 0.2 : 1;
    shell.castShadow = !glass;
    shell.renderOrder = glass ? 2 : 0;
  }

  portalNear(map, x, y) {
    return map.streets.some((r) => (r.e.start < 0 && Math.hypot(r.at(0).x - x, r.at(0).y - y) < 34) || (r.e.end < 0 && Math.hypot(r.at(r.e.len).x - x, r.at(r.e.len).y - y) < 34));
  }

  // The light each street lamp throws on the road.
  lampPools(lamps) {
    const g = new THREE.CircleGeometry(1, 28).rotateX(-Math.PI / 2);
    this.poolMaterial = new THREE.ShaderMaterial({
      transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, uniforms: glow, polygonOffset: true, polygonOffsetFactor: -3, polygonOffsetUnits: -3,
      vertexShader: 'varying vec2 vP; void main() { vP = position.xz; gl_Position = projectionMatrix * modelViewMatrix * instanceMatrix * vec4(position, 1.0); }',
      fragmentShader: 'uniform float uNight; varying vec2 vP; void main() { float a = pow(max(0.0, 1.0 - length(vP)), 1.5); gl_FragColor = vec4(vec3(1.0, 0.74, 0.42) * a * 0.42 * uNight, 1.0); }',
    });
    const m = new THREE.InstancedMesh(g, this.poolMaterial, Math.max(1, lamps.length)), t = new THREE.Matrix4();
    lamps.forEach((l, i) => m.setMatrixAt(i, t.makeScale(11, 1, 11).setPosition(l.out.x, l.out.z + 0.17, -l.out.y)));
    m.count = lamps.length;
    m.renderOrder = 2;
    m.computeBoundingSphere();
    return m;
  }

  update(time, crosswalks) { this.people.update(time, crosswalks); }

  dispose() {
    this.plan?.texture.dispose();
    this.group.traverse((o) => {
      if (o.isInstancedMesh) o.dispose();
      if (o.geometry && !o.geometry.userData.shared) o.geometry.dispose();
    });
  }
}

// Strollers on the pavements and walkers waiting for, then using, the zebra.
class People {
  constructor(map, field, rnd, town, quality) {
    this.map = map;
    this.walkers = [];
    if (town) {
      const streets = map.streets.filter((r) => r.e.len > 45 && Math.abs(r.at(0).yaw - r.at(r.e.len).yaw) < 0.05);
      for (let k = 0; k < 70 * quality; k++) {
        const r = streets[Math.floor(rnd() * streets.length)];
        if (r) this.walkers.push({ r, lo: r.e.start < 0 ? 20 : 3, hi: r.e.len - (r.e.end < 0 ? 20 : 3), at: rnd(), pace: (0.9 + rnd() * 0.7) * (rnd() < 0.5 ? -1 : 1), side: 1.25 + rnd() * 0.75, step: rnd() * 6 });
      }
    }
    this.queue = [];
    // Two rows of four on each side; the two sides walk in each other's gaps.
    for (const c of map.world.crosswalks) for (let k = 0; k < 16; k++) {
      const from = k % 2, n = k >> 1, slot = (c.width - 0.4) / 8;
      this.queue.push({ c, from, lane: (2 * (n % 4) + from - 3.5 + (rnd() - 0.5) * 0.3) * slot, late: rnd() * 0.08 + (n > 3 ? 0.08 : 0), wait: 0.55 + (n > 3 ? 0.8 : 0) + rnd() * 0.3, step: rnd() * 6 });
    }
    const tints = [0xb3433a, 0x35608f, 0xe1ddd2, 0x4d6b45, 0xc99b3b, 0x3c3f46, 0x8b5a83, 0x6fa0a8];
    this.mesh = scatter('person', [...this.walkers, ...this.queue].map((_, i) => ({ x: 0, y: 0, tint: tints[i % tints.length] })));
    this.mesh.frustumCulled = false;
    this.crossed = map.world.crosswalks.map(() => 0);      // which side everybody is on
    this.last = map.world.crosswalks.map(() => 'wait');
  }
  update(time, states) {
    const m = new THREE.Matrix4(), q = new THREE.Quaternion(), up = new THREE.Vector3(0, 1, 0), one = new THREE.Vector3(1, 1, 1);
    let i = 0;
    const put = (x, y, z, yaw, phase, moving) => {
      const bob = moving ? Math.abs(Math.sin(phase)) * 0.045 : 0;
      m.compose(new THREE.Vector3(x, z + bob, -y), q.setFromAxisAngle(up, yaw), one);
      this.mesh.setMatrixAt(i++, m);
    };
    for (const w of this.walkers) {
      const span = w.hi - w.lo, u = (((w.at * span * 2 + time * Math.abs(w.pace)) % (span * 2)) + span * 2) % (span * 2);     // there and back
      const back = u > span, s = w.lo + (back ? 2 * span - u : u), bay = this.bays?.find((b) => b.ribbon === w.r && s > b.s0 && s < b.s1), p = w.r.at(s, this.map.right(w.r, s) + w.side + (bay ? bay.width * Math.min(1, (s - bay.s0) / 3, (bay.s1 - s) / 3) : 0));
      put(p.x, p.y, KERB, p.yaw + (back ? Math.PI : 0), time * 5.5 + w.step, true);
    }
    states?.forEach((s, k) => { if (this.last[k] === 'walk' && s.state !== 'walk') this.crossed[k] ^= 1; this.last[k] = s.state; });
    for (const w of this.queue) {
      const n = this.map.world.crosswalks.indexOf(w.c), st = states?.[n], [ax, ay] = w.c.a, [bx, by] = w.c.b;
      const L = Math.hypot(bx - ax, by - ay), ux = (bx - ax) / L, uy = (by - ay) / L, away = w.from ^ this.crossed[n];
      const k = st?.state === 'walk' ? Math.min(1, Math.max(0, (st.k - w.late) / 0.76)) : 0;
      const t0 = away ? L + w.wait : -w.wait, t1 = away ? -w.wait : L + w.wait, t = t0 + (t1 - t0) * k;
      put(ax + ux * t - uy * w.lane, ay + uy * t + ux * w.lane, t > 0 && t < L ? 0.01 : KERB, Math.atan2(uy, ux) + (away ? Math.PI : 0), time * 7 + w.step, k > 0 && k < 1);
    }
    this.mesh.instanceMatrix.needsUpdate = true;
  }
}
