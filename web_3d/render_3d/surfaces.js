// Asphalt, kerbs, pavements, medians, ground and everything painted on the road.
import * as THREE from '../vendor/three/three.module.js';

export const KERB = 0.14;          // m
export const PAVEMENT = 3.6;       // m wide

// World noise in GLSL, shared by the surfaces.
const NOISE = /* glsl */`
float hash2(vec2 p) { p = fract(p * vec2(123.34, 456.21)); p += dot(p, p + 45.32); return fract(p.x * p.y); }
float noise2(vec2 p) {
  vec2 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
  return mix(mix(hash2(i), hash2(i + vec2(1, 0)), f.x), mix(hash2(i + vec2(0, 1)), hash2(i + vec2(1, 1)), f.x), f.y);
}
float fbm(vec2 p) { return noise2(p) * 0.5 + noise2(p * 2.1 + 7.0) * 0.3 + noise2(p * 4.3 + 3.0) * 0.2; }
`;

export const ground = {
  uWet: { value: 0 },              // 0 dry .. 1 pouring
  uMirror: { value: null }, uMirrorOn: { value: 0 }, uScreen: { value: new THREE.Vector2(1, 1) },
  // Real places: aerial photo, plan of parks and water, and the circle they were cut from.
  uMode: { value: 0 },             // 0 drawn, 1 photo with asphalt over it, 2 photo only
  uPhoto: { value: null }, uPlan: { value: null },
  uBox: { value: 1 },              // m, half the side of the square that photo and plan cover
  uRim: { value: 1e9 },            // m, radius of the circle
  uClock: { value: 0 },
};

// How much of the photo shows through each surface.
const REAL = (share) => /* glsl */`
  {
    float far_ = length(at);
    vec2 uv = vec2(at.x, -at.y) / (2.0 * uBox) + 0.5;
    if (uMode > 0.5 && max(abs(at.x), abs(at.y)) < uBox) {
      vec3 photo = texture2D(uPhoto, uv).rgb * (1.0 - 0.34 * uWet);
      c = mix(c, photo, ${share});
    }
    // The model ends at the circle: a dark edge, then plain ground.
    float out_ = smoothstep(uRim + 1.0, uRim + 46.0, far_);
    vec3 plain = vec3(0.165, 0.172, 0.168) * (0.93 + 0.14 * fbm(at * 0.03)) * (1.0 - 0.3 * uWet);
    c = mix(c, plain, out_); rough = mix(rough, 0.95, out_);
    c *= 1.0 - 0.72 * (1.0 - smoothstep(0.35, 1.5, abs(far_ - uRim - 1.6)));
  }
`;

// Standard material whose colour and gloss are computed from the world position.
// `body` may use `at` (world x, -y), `edge` (metres to the kerb), and set c, rough.
export function surfaceMaterial(key, body, extra = {}, share = '') {
  if (share) { body += REAL(share); key += '-real'; }
  const m = new THREE.MeshStandardMaterial({ roughness: 1, metalness: 0, ...extra });
  m.onBeforeCompile = (sh) => {
    Object.assign(sh.uniforms, ground);
    sh.vertexShader = sh.vertexShader
      .replace('#include <common>', '#include <common>\nattribute float aEdge; varying float vEdge; varying vec3 vAt;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvEdge = aEdge; vAt = (modelMatrix * vec4(position, 1.0)).xyz;');
    sh.fragmentShader = sh.fragmentShader
      .replace('#include <common>', `#include <common>\nuniform float uWet, uMirrorOn, uMode, uBox, uRim, uClock; uniform sampler2D uMirror, uPhoto, uPlan; uniform vec2 uScreen; varying float vEdge; varying vec3 vAt;\n${NOISE}\nfloat gRough;`)
      .replace('#include <color_fragment>', /* glsl */`#include <color_fragment>
        { vec2 at = vAt.xz; float edge = vEdge; vec3 c = diffuseColor.rgb; float rough = 0.95;
          ${body}
          diffuseColor.rgb = c; gRough = rough; }`)
      .replace('#include <roughnessmap_fragment>', 'float roughnessFactor = gRough;')
      .replace('#include <opaque_fragment>', /* glsl */`
        if (uMirrorOn > 0.5 && gRough < 0.6) {
          // Ripples shake the picture sideways; rough asphalt smears it downwards.
          float flat_ = smoothstep(0.36, 0.05, gRough), away = 1.0 - clamp(normalize(cameraPosition - vAt).y, 0.0, 1.0);
          vec2 uv = gl_FragCoord.xy / uScreen; uv.x = 1.0 - uv.x;
          uv.x += (noise2(vAt.xz * 7.0) - 0.5) * mix(0.012, 0.004, flat_);
          float smear = mix(0.05, 0.008, flat_); vec3 seen = vec3(0.0);
          for (int i = 0; i < 6; i++) seen += min(texture2D(uMirror, uv + vec2(0.0, (float(i) - 2.5 + hash2(vAt.xz * 31.0)) * smear * 0.33)).rgb, vec3(3.0));
          outgoingLight = mix(outgoingLight, seen / 6.0, uWet * (0.07 + 0.72 * away * away * away) * mix(0.55, 1.0, flat_));
        }
        #include <opaque_fragment>`);
  };
  m.customProgramCacheKey = () => 'surface-' + key;
  return m;
}

export const ASPHALT = /* glsl */`
  float big = fbm(at * 0.06), mid = fbm(at * 0.45), grit = hash2(floor(at * 38.0));
  float fade = clamp(1.0 - length(cameraPosition - vAt) / 60.0, 0.0, 1.0);
  c = vec3(0.105, 0.108, 0.115) * (0.82 + 0.35 * big + 0.16 * mid) + (grit - 0.5) * 0.035 * fade;
  // Repaired patches and the dirt that collects along the kerb.
  float patchy = step(0.86, noise2(floor(at * vec2(0.24, 0.38)) + 3.0));
  c *= 1.0 - 0.16 * patchy;
  c = mix(c, vec3(0.14, 0.13, 0.115), 0.45 * smoothstep(-0.9, -0.05, edge));
  float crack = abs(noise2(at * 0.9) - 0.5);
  c *= 1.0 - 0.22 * (1.0 - smoothstep(0.0, 0.006, crack)) * smoothstep(0.55, 0.65, big) * fade;
  rough = 0.9 - 0.08 * mid;
  // Rain darkens everything and stands in the hollows.
  float pool = smoothstep(0.52, 0.66, fbm(at * 0.16 + 11.0)) * uWet;
  c *= 1.0 - 0.42 * uWet;
  rough = mix(rough, 0.34, uWet);
  rough = mix(rough, 0.05, pool);
`;

const PAVING = /* glsl */`
  vec2 slab = at / vec2(0.6, 0.6); vec2 cell = floor(slab), in_ = fract(slab);
  float fade = clamp(1.0 - length(cameraPosition - vAt) / 70.0, 0.0, 1.0);
  float joint = max(step(0.955, in_.x), step(0.955, in_.y)) * fade;
  c = vec3(0.44, 0.43, 0.41) * (0.88 + 0.16 * hash2(cell) * fade + 0.16 * fbm(at * 0.2));
  c *= 1.0 - 0.35 * joint;
  float stone = 1.0 - smoothstep(0.24, 0.27, edge);
  float block = step(0.97, fract((at.x + at.y) * 0.7)) * fade;
  c = mix(c, vec3(0.56, 0.56, 0.54) * (1.0 - 0.3 * block), stone);
  c *= 1.0 - 0.35 * uWet; rough = mix(0.92, 0.38, uWet);
`;

const PLANTED = /* glsl */`
  float g = fbm(at * 0.35), blade = hash2(floor(at * 14.0));
  c = mix(vec3(0.10, 0.17, 0.05), vec3(0.19, 0.25, 0.08), g) * (0.8 + 0.35 * blade);
  float stone = 1.0 - smoothstep(0.26, 0.3, edge);
  c = mix(c, vec3(0.56, 0.56, 0.54), stone);
  c *= 1.0 - 0.25 * uWet; rough = 0.95;
`;

// Courtyards and verges: paving near the street in town, meadow elsewhere.
const LAND = /* glsl */`
  float g = fbm(at * 0.05), h = fbm(at * 0.4), blade = hash2(floor(at * 9.0));
  float fade = clamp(1.0 - length(cameraPosition - vAt) / 90.0, 0.0, 1.0);
  vec3 grass = mix(vec3(0.10, 0.16, 0.055), vec3(0.22, 0.25, 0.09), 0.6 * g + 0.4 * h) * (0.9 + 0.25 * (blade - 0.5) * fade);
  #ifdef TOWN
    vec2 cell = floor(at / 1.2);
    vec3 yard = vec3(0.31, 0.305, 0.29) * (0.88 + 0.10 * hash2(cell) * fade + 0.16 * h);
    float lawn = smoothstep(0.56, 0.585, fbm(at * 0.028 + 4.0));
    c = mix(mix(yard, grass, lawn), vec3(0.225, 0.235, 0.185) * (0.9 + 0.2 * g), smoothstep(70.0, 150.0, length(at) - 190.0));
    // Out where nothing is modelled, a plan of streets and blocks.
    vec2 plan = abs(fract(at / 95.0) - 0.5); float lane = smoothstep(0.448, 0.455, max(plan.x, plan.y)) * smoothstep(20.0, 60.0, length(at) - 250.0);
    c = mix(c * (0.85 + 0.3 * hash2(floor(at / 95.0))), vec3(0.15, 0.152, 0.158), lane * 0.85);
  #else
    // Farmland: fields of different crops, with a darker hedge line between them.
    vec2 lot = at / vec2(210.0, 140.0) + vec2(0.0, 0.37 * floor(at.x / 210.0)), plot = floor(lot), in_ = abs(fract(lot) - 0.5);
    float crop = hash2(plot + 3.0), away = smoothstep(26.0, 27.0, edge);
    vec3 field = crop < 0.35 ? vec3(0.30, 0.27, 0.11) : crop < 0.6 ? vec3(0.15, 0.22, 0.06) : crop < 0.75 ? vec3(0.19, 0.145, 0.09) : grass;
    field *= 0.88 + 0.24 * h;
    field = mix(field, vec3(0.075, 0.12, 0.04), smoothstep(0.483, 0.488, max(in_.x, in_.y)));
    c = mix(grass, field, away);
  #endif
  c *= 1.0 - 0.3 * uWet; rough = mix(0.96, 0.7, uWet);
`;

// Ground between the streets of a real place: yards, with parks and water from the map.
const PLACE = /* glsl */`
  float g = fbm(at * 0.05), h = fbm(at * 0.4), blade = hash2(floor(at * 9.0));
  float fade = clamp(1.0 - length(cameraPosition - vAt) / 90.0, 0.0, 1.0);
  vec4 plan = max(abs(at.x), abs(at.y)) < uBox ? texture2D(uPlan, vec2(at.x, -at.y) / (2.0 * uBox) + 0.5) : vec4(0.0);
  vec3 grass = mix(vec3(0.10, 0.17, 0.05), vec3(0.20, 0.26, 0.09), 0.6 * g + 0.4 * h) * (0.9 + 0.25 * (blade - 0.5) * fade);
  c = vec3(0.335, 0.33, 0.315) * (0.9 + 0.08 * hash2(floor(at / 1.2)) * fade + 0.14 * h);
  float green = smoothstep(0.35, 0.65, plan.g), water = smoothstep(0.42, 0.58, plan.b);
  c = mix(c, grass, green);
  c *= 1.0 - 0.3 * uWet; rough = mix(0.96, 0.7, uWet);
`, WATER = /* glsl */`
  {
    // Shallow at the bank, with small waves that break up the reflection.
    float wave = noise2(at * 1.3 + vec2(uClock * 0.35, uClock * 0.2)) + noise2(at * 2.9 - vec2(uClock * 0.5, 0.0)) * 0.6;
    vec3 deep = mix(vec3(0.045, 0.10, 0.115), vec3(0.09, 0.17, 0.18), 0.35 * wave) * (0.75 + 0.25 * smoothstep(0.5, 1.0, plan.b));
    float stay = water * (1.0 - smoothstep(uRim, uRim + 20.0, length(at)));
    c = mix(c, uMode > 0.5 ? mix(c, deep, 0.45) : deep, stay); rough = mix(rough, 0.05 + 0.10 * wave, stay);
  }
`;

// Lay-bys are let into the pavement: pixels they have marked are left alone (see items.js).
const HOLES = { stencilWrite: true, stencilFunc: THREE.NotEqualStencilFunc, stencilRef: 1 };

class Soup {                       // growing triangle list
  constructor() { this.p = []; this.e = []; }
  add = (x, y, edge, z) => { this.p.push(x, z, -y); this.e.push(edge); };
  mesh(material, { up = true, lift = 0 } = {}) {
    const g = new THREE.BufferGeometry(), pos = new Float32Array(this.p);
    if (lift) for (let i = 1; i < pos.length; i += 3) pos[i] += lift;
    g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    g.setAttribute('aEdge', new THREE.BufferAttribute(new Float32Array(this.e), 1));
    if (up) {
      const n = new Float32Array(pos.length);
      for (let i = 1; i < n.length; i += 3) n[i] = 1;
      g.setAttribute('normal', new THREE.BufferAttribute(n, 3));
    } else {
      g.computeVertexNormals();
    }
    const m = new THREE.Mesh(g, material);
    m.receiveShadow = true;
    return m;
  }
}

export function buildSurfaces(map, field, { town }) {
  const group = new THREE.Group(), real = map.real;
  // On a photo, pavements and verges are the photo; asphalt keeps a dark layer of its own.
  const all = real ? '1.0' : '', part = real ? '(uMode > 1.5 ? 1.0 : 0.45)' : '';
  const shoulder = town ? 0 : 2.6;                       // open roads get a hard shoulder instead of a kerb
  const road = new Soup();
  field.band(-1e6, shoulder, null, (x, y, v, z) => road.add(x, y, v - shoulder, z), -1e6, shoulder - 1);
  group.add(road.mesh(surfaceMaterial('asphalt', ASPHALT, {}, part)));

  if (town) {
    const pave = new Soup(), green = new Soup(), kerb = new Soup();
    // In a drawn town the left of a road is its planted median. A real place says itself what is green.
    field.band(0, PAVEMENT, real ? null : (k) => field.side[k] > 0, (x, y, v, z) => pave.add(x, y, v, z + KERB), 0.5);
    if (!real) field.band(0, 1e6, (k) => field.side[k] < 0 && field.f[k] < 60, (x, y, v, z) => green.add(x, y, v, z + KERB), 0.5);
    field.contour(0, (a, b) => {
      for (const [p, h] of [[a, 0], [b, KERB], [b, 0], [a, 0], [a, KERB], [b, KERB]]) kerb.add(p[0], p[1], 0, p[2] + h);
    });
    group.add(pave.mesh(surfaceMaterial('paving', PAVING, { ...HOLES }, all)), green.mesh(surfaceMaterial('planted', PLANTED, { ...HOLES }, all)));
    group.add(kerb.mesh(surfaceMaterial('paving', PAVING, { side: THREE.DoubleSide, ...HOLES }, all), { up: false }));
  }

  // The land falls away from raised roads.
  const near = town ? PAVEMENT : shoulder;
  const fall = (v, z) => { const t = Math.min(1, Math.max(0, (v - near) / 22)); return z * (1 - t * t * (3 - 2 * t)); };
  const land = new Soup();
  field.band(near, 1e6, !town || real ? null : (k) => field.side[k] > 0, (x, y, v, z) => land.add(x, y, v, fall(v, z) + (town ? KERB - 0.02 : -0.04)), town ? near : 28);
  const material = real ? surfaceMaterial('place', PLACE + REAL(all) + WATER, { ...HOLES }) : surfaceMaterial('land-' + town, (town ? '#define TOWN\n' : '') + LAND, { ...HOLES });
  group.add(land.mesh(material, { up: town }));
  // Beyond the grid, out to the haze. A sheet below everything closes the hairline cracks between large and small pieces.
  const far = new Soup(), { ox, oy } = field, x1 = ox + (field.nx - 1) * field.cell, y1 = oy + (field.ny - 1) * field.cell, h = town ? KERB - 0.02 : -0.04, R = 2600;
  for (const [ax, ay, bx, by] of [[-R, -R, R, oy], [-R, y1, R, R], [-R, oy, ox, y1], [x1, oy, R, y1]])
    for (const [x, y] of [[ax, ay], [bx, ay], [bx, by], [ax, ay], [bx, by], [ax, by]]) far.add(x, y, 99, h);
  if (real) for (const [x, y] of [[ox, oy], [x1, oy], [x1, y1], [ox, oy], [x1, y1], [ox, y1]]) far.add(x, y, 99, -0.05);
  group.add(far.mesh(material));
  return group;
}

// ----------------------------------------------------------------- paint ----

// Flat shapes that follow a ribbon, a hair above the asphalt.
export class Paint {
  constructor(map) { this.map = map; this.p = []; this.c = []; this.uv = []; }

  quad(a, b, c, d, color) {
    const col = new THREE.Color(color);
    if ((b.x - a.x) * (c.y - a.y) < (b.y - a.y) * (c.x - a.x)) [b, d] = [d, b];           // counter-clockwise from above
    for (const q of [a, b, c, a, c, d]) { this.p.push(q.x, (q.z ?? 0) + 0.012, -q.y); this.c.push(col.r, col.g, col.b); }
  }
  strip(r, s0, s1, d0, d1, color = 0xe6e6e0) {
    if (s1 - s0 < 0.02) return;
    const n = Math.max(1, Math.ceil((s1 - s0) / (r.e.connector || r.curved ? 1 : this.map.real ? 2.5 : 6)));
    for (let i = 0; i < n; i++) {
      const a = s0 + (s1 - s0) * i / n, b = s0 + (s1 - s0) * (i + 1) / n;
      this.quad(r.at(a, d1), r.at(b, d1), r.at(b, d0), r.at(a, d0), color);
    }
  }
  dashes(r, s0, s1, d, w, on, off, color) {
    for (let s = s0; s < s1; s += on + off) this.strip(r, s, Math.min(s + on, s1), d - w / 2, d + w / 2, color);
  }
  // A polygon in (forward, right) metres about (s, d), as a triangle fan.
  shape(r, s, d, pts, color = 0xe6e6e0) {
    const col = new THREE.Color(color), q = pts.map(([f, t]) => r.at(s + f, d + t));
    for (let i = 1; i + 1 < q.length; i++) {
      const area = (q[i].x - q[0].x) * (q[i + 1].y - q[0].y) - (q[i].y - q[0].y) * (q[i + 1].x - q[0].x);
      for (const v of area > 0 ? [q[0], q[i], q[i + 1]] : [q[0], q[i + 1], q[i]]) { this.p.push(v.x, v.z + 0.02, -v.y); this.c.push(col.r, col.g, col.b); }
    }
  }
  arrow(r, s, d, turns) {
    const w = 0.09;
    if (turns.has('straight')) {
      this.shape(r, s, d, [[0, -w], [2.9, -w], [2.9, w], [0, w]]);
      this.shape(r, s, d, [[2.8, -0.38], [4.2, 0], [2.8, 0.38]]);
    }
    for (const [name, q] of [['left', -r.side], ['right', r.side]]) {
      if (!turns.has(name)) continue;
      const base = turns.has('straight') ? 1.2 : 2.6;
      this.shape(r, s, d, [[0, -w], [base + 0.16, -w], [base + 0.16, w], [0, w]]);
      this.shape(r, s, d, [[base - 0.16, 0], [base + 0.16, 0], [base + 0.16, 0.5 * q], [base - 0.16, 0.5 * q]]);
      this.shape(r, s, d, [[base - 0.62, 0.48 * q], [base, 1.12 * q], [base + 0.62, 0.48 * q]]);
    }
  }
  mesh() {
    const g = new THREE.BufferGeometry(), n = this.p.length / 3;
    g.setAttribute('position', new THREE.Float32BufferAttribute(this.p, 3));
    g.setAttribute('color', new THREE.Float32BufferAttribute(this.c, 3));
    g.setAttribute('aEdge', new THREE.BufferAttribute(new Float32Array(n), 1));
    const nn = new Float32Array(n * 3);
    for (let i = 1; i < nn.length; i += 3) nn[i] = 1;
    g.setAttribute('normal', new THREE.BufferAttribute(nn, 3));
    const m = surfaceMaterial('paint', /* glsl */`
      float worn = fbm(at * 2.3) * 0.6 + fbm(at * 0.2) * 0.4;
      c *= 0.72 + 0.4 * (1.0 - worn);
      if (hash2(floor(at * 22.0)) < smoothstep(0.55, 0.95, worn) * 0.8) c = mix(c, vec3(0.12), 0.7);
      c *= 1.0 - 0.2 * uWet; rough = mix(0.75, 0.2, uWet);`,
      { vertexColors: true, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 });
    const mesh = new THREE.Mesh(g, m);
    mesh.receiveShadow = true;
    return mesh;
  }
}

const YELLOW = 0xd9a520, WHITE = 0xe6e6e0;

// Turns allowed from each lane, worked out from the junction paths that start there.
export function laneTurns(map, r) {
  const lanes = Array.from({ length: r.e.lanes }, () => new Set());
  const end = r.at(r.e.len), w = r.e.width / r.e.lanes;
  for (const l of r.e.links) {
    const c = map.ribbons[l.to], p = c.at(0), d = ((p.x - end.x) * Math.sin(end.yaw) - (p.y - end.y) * Math.cos(end.yaw)) * r.side;
    if (map.bans.has(l.to)) continue;
    for (let i = 0; i < r.e.lanes; i++) if (Math.abs(-r.half + (i + 0.5) * w - d) < c.half) lanes[i].add(l.turn === 'left' || l.turn === 'right' ? l.turn : 'straight');
  }
  return lanes;
}

export function buildPaint(map, field, { town }) {
  const p = new Paint(map);
  for (const r of map.streets) {
    const { e } = r, junction = map.world.junctions[e.end], signal = junction && junction.signal >= 0;
    r.curved = Math.abs(r.at(0).yaw - r.at(e.len).yaw) > 0.05;
    const ring = map.real ? e.ring : r.curved;
    const w = e.width / e.lanes, stop = e.end >= 0 ? e.stop : e.len;
    const solid = signal ? Math.max(0, stop - 32) : stop;
    for (let i = 1; i < e.lanes; i++) {
      const d = -r.half + i * w;
      p.dashes(r, 0, solid, d, 0.13, town ? 3 : 6, town ? 4.5 : 9);
      if (signal) p.strip(r, solid, stop, d - 0.065, d + 0.065);
    }
    const mate = map.beside(r), gap = mate?.gap, slim = map.real && r.half < 3.2;
    if (gap !== undefined && gap < 1.2) {
      if (!mate.facing) p.dashes(r, 0, stop, -r.half, 0.13, 3, 4.5);
      else if (slim) p.dashes(r, 0, e.len, -r.half, 0.13, 3, 4.5, YELLOW);                       // small streets have no solid line in the middle
      else p.strip(r, 0, e.len, -r.half - 0.02, -r.half + 0.11, YELLOW);
    } else if (slim) { /* a lane between two kerbs needs no lines */ }
    else if (!ring) p.strip(r, 0, e.len, -r.half + 0.12, -r.half + 0.26, town ? YELLOW : WHITE);
    if (!town || e.lanes >= 3) p.strip(r, 0, e.len, r.half - 0.26, r.half - 0.12);
    if (ring) p.strip(r, 0, e.len, -r.half + 0.12, -r.half + 0.24, YELLOW);

    if (signal) {
      p.strip(r, stop + 0.25, stop + 0.65, -r.half + 0.3, r.half - 0.15);
      const turns = laneTurns(map, r);
      for (const back of [9, 34]) if (stop - back > 12) turns.forEach((t, i) => t.size && p.arrow(r, stop - back - 4, -r.half + (i + 0.5) * w, t));
      if (e.box) {
        // Where motorbikes gather in front of the cars.
        p.strip(r, stop + 0.75, e.stopBike + 0.1, -r.half + 0.3, r.half - 0.15, 0x8f3b30);
        p.strip(r, e.stopBike + 0.1, e.stopBike + 0.4, -r.half + 0.3, r.half - 0.15);
        for (let i = 0; i < e.lanes; i++) bikeSign(p, r, (stop + e.stopBike) / 2 + 0.3, -r.half + (i + 0.5) * w);
      }
      // Zebra across the whole arm, just inside the junction.
      const span = r.half * 2 + (mate ? mate.gap + mate.other.half * 2 : 0);
      const once = !mate || mate.facing || mate.other.e.id < e.id;                                 // both sides end here: one zebra will do
      for (let d = r.half + 2.5; once && d > r.half - span - 2.5; d -= 0.95) {
        const inside = [1.0, 4.2].every((f) => [0, 0.5].every((q) => { const a = r.at(e.len + f, d - q); return field.sample(a.x, a.y) < -0.12; }));
        if (inside) p.strip(r, e.len + 1.0, e.len + 4.2, d - 0.5, d);
      }
    } else if (junction && !ring) {
      const yields = map.real ? e.yields : junction.roundabout || e.links.some((l) => map.world.edges[l.to].group < 0 && isMinor(map, r));
      if (yields) {
        for (let d = -r.half + 0.35; d < r.half - 0.4; d += 0.75) p.shape(r, stop + 0.3, d, [[0.75, 0], [0.75, 0.5], [0, 0.25]]);
        if (stop > 22) p.shape(r, stop - 12, 0, [[0, 0], [3.2, -0.75], [3.2, 0.75]]);
        if (!junction.roundabout && stop > 34) laneTurns(map, r).forEach((t, i) => p.arrow(r, stop - 24, -r.half + (i + 0.5) * w, t));
      }
    }
    if (map.real && !mate?.facing && !ring) for (let s = 14; s < stop - 46; s += 70) for (let i = 0; i < e.lanes; i++) p.arrow(r, s, -r.half + (i + 0.5) * w, new Set(['straight']));
    for (const b of map.bays.get(e.id) ?? []) {
      if (b.bayWidth < 1) {                                // the bus stops in its lane
        letters(p, r, b.bay0 + 4, r.half - w / 2, 'BUS', YELLOW);
        letters(p, r, b.bay1 - 8, r.half - w / 2, 'BUS', YELLOW);
        continue;
      }
      p.dashes(r, b.bay0 - 8, b.bay1 + 8, r.half, 0.15, 1.5, 1.5, YELLOW);
      letters(p, r, b.bay0 + 8, r.half + b.bayWidth / 2, 'BUS', YELLOW);
      letters(p, r, b.bay0 + 38, r.half + b.bayWidth / 2, 'BUS', YELLOW);
    }
  }
  for (const c of map.world.crosswalks) {
    const [ax, ay] = c.a, [bx, by] = c.b, L = Math.hypot(bx - ax, by - ay), ux = (bx - ax) / L, uy = (by - ay) / L, h = c.width / 2;
    for (let t = 1.7; t < L - 1.9; t += 0.95) {
      const at = (q, k) => ({ x: ax + ux * q - uy * k, y: ay + uy * q + ux * k, z: 0 });
      p.quad(at(t, -h), at(t + 0.5, -h), at(t + 0.5, h), at(t, h), WHITE);
    }
    for (const r of map.streets) {
      const q = r.project((ax + bx) / 2, (ay + by) / 2);
      if (Math.abs(q.d) > r.half + 6 || q.s < 8 || q.s > r.e.len - 8) continue;
      const s = q.s - h - 1.0;
      p.strip(r, s, s + 0.35, -r.half + 0.3, r.half - 0.15);
      for (let k = 0; k < 6; k++) p.strip(r, s - 3 - k * 2.4, s - 1.8 - k * 2.4, r.half - 0.55 - (k % 2) * 0.25, r.half - 0.4 - (k % 2) * 0.25);
    }
  }
  return p.mesh();
}

// The side road of an unsignalled junction is the one that has to turn.
const isMinor = (map, r) => !r.e.links.some((l) => map.world.edges[l.to].turn === 'straight');

function bikeSign(p, r, s, d) {
  const ring = (f, t, R) => {
    for (let k = 0; k < 10; k++) {
      const a = (k / 10) * Math.PI * 2, b = ((k + 1) / 10) * Math.PI * 2, q = R * 0.72;
      p.shape(r, s, d, [[f + Math.cos(a) * R, t + Math.sin(a) * R], [f + Math.cos(b) * R, t + Math.sin(b) * R], [f + Math.cos(b) * q, t + Math.sin(b) * q], [f + Math.cos(a) * q, t + Math.sin(a) * q]]);
    }
  };
  ring(-0.35, -0.62, 0.42); ring(-0.35, 0.62, 0.42);
  const bar = (f0, t0, f1, t1) => {
    const l = Math.hypot(f1 - f0, t1 - t0), nx = -(t1 - t0) / l * 0.06, ny = (f1 - f0) / l * 0.06;
    p.shape(r, s, d, [[f0 + nx, t0 + ny], [f1 + nx, t1 + ny], [f1 - nx, t1 - ny], [f0 - nx, t0 - ny]]);
  };
  bar(-0.35, -0.62, 0.35, -0.25); bar(0.35, -0.25, 0.3, 0.4); bar(-0.35, 0.62, 0.75, 0.38); bar(-0.35, 0, 0.35, -0.25); bar(-0.35, 0, 0.35, 0.42); bar(0.75, 0.38, 0.78, 0.1);
}

// Road lettering, stretched along the road so drivers can read it. 3 x 5 cells.
const GLYPH = { B: '110101110101110', U: '101101101101111', S: '011100010001110', T: '111010010010010', O: '111101101101111', P: '111101111100100' };
function letters(p, r, s, d, text, color) {
  const w = 0.26, h = 0.62, all = text.length * 4 * w - w;
  [...text].forEach((ch, n) => [...GLYPH[ch]].forEach((on, i) => {
    if (on === '0') return;
    const row = Math.floor(i / 3), t = (-all / 2 + (n * 4 + i % 3) * w) * r.side, f = (4 - row) * h, u = t + w * r.side;
    p.shape(r, s, d, [[f, t], [f + h, t], [f + h, u], [f, u]], color);
  }));
}
