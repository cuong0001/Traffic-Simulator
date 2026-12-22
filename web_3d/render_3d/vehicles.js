// The fleet. Each class is one merged mesh drawn with instancing, near and far
// versions of it, so 500 vehicles cost about a dozen draw calls. Wheels, lamps
// and paint are moved by the vertex shader from a few numbers per vehicle.
import * as THREE from '../vendor/three/three.module.js';
import { Builder, LAMP, SURFACE, box, loft, slab, tube, wheel } from './kit.js';
import { F, FLAG } from './stream.js';

export const CLASSES = ['Motorbike', 'Car', 'Van', 'Bus', 'Truck', 'Ambulance', 'Police'];

// Real road fleets are mostly white, grey and black, with a few colours.
const PAINTS = [0xf2f3f3, 0xf2f3f3, 0xd5d8da, 0xa3a9ae, 0x6d747a, 0x33383d, 0x1b1e22, 0x9b1c1f, 0xc23a22, 0x1d3f73, 0x2f6aa3, 0x1f5a45, 0xc79a2b, 0x7b5a3c];
const BIKE_PAINTS = [0xc22525, 0x1c1f24, 0xe9ebec, 0x1f5fae, 0xdb7a1c, 0x2d8a5b, 0x74797e, 0x5b2a86];
const BUS_PAINTS = [0x1f6f8b, 0xc8452f, 0x2f7d4f, 0xd9a21b];
const TRUCK_PAINTS = [0xe8eaea, 0x2a5a92, 0xb23b2b, 0x3d6b4a, 0xd98e2b];
const pick = (list, seed) => list[Math.min(list.length - 1, Math.floor(seed * list.length))];

// ---------------------------------------------------------------- models ----
// Forward is +x, up is +y, the ground is y = 0. The numbers match ClassSpec in
// sim_core, so what you see is exactly what collides.

function police(near) {                                                     // the car, in service
  const b = new Builder(), L = 2.2, navy = { color: 0x14306e, rough: 0.4, metal: 0.1 }, lime = { color: 0xc6e01e, rough: 0.5, metal: 0 };
  const lamp = (color, channel) => ({ color, rough: 0.2, metal: 0.1, lamp: channel });
  car(near, b);
  for (let k = 0; k < (near ? 9 : 3); k++) { const w = 3.0 / (near ? 9 : 3); b.both(box(w, 0.13, 0.012, -1.32 + (k + 0.5) * w, 0.6, 0.9), near && k % 2 ? lime : navy); }
  b.both(box(3.0, 0.1, 0.012, 0.18, 0.72, 0.896), navy);
  b.add(slab(0.3, 0.05, 1.16, -0.42, 1.47, 0), 'plastic');
  b.add(slab(0.25, 0.13, 0.52, -0.42, 1.55, -0.32), lamp(0x7a0f14, LAMP.red)).add(slab(0.25, 0.13, 0.52, -0.42, 1.55, 0.32), lamp(0x12307a, LAMP.blue));
  b.add(slab(0.05, 0.07, 0.2, L, 0.62, 0.22), lamp(0x12307a, LAMP.blue)).add(slab(0.05, 0.07, 0.2, L, 0.62, -0.22), lamp(0x7a0f14, LAMP.red));
  const g = b.build(), kx = 4.6 / 4.4, kz = 1.85 / 1.8, w = g.attributes.aWheel;               // a little larger than the family car
  for (let i = 0; i < w.count; i++) { w.setX(i, w.getX(i) * kx); w.setZ(i, w.getZ(i) * kz); }
  return g.scale(kx, 1, kz);
}

function car(near, onto) {
  const b = onto ?? new Builder(), seg = near ? 3 : 1;
  const L = 2.2, W = 0.9;
  // Lower body: nose, bonnet, doors, boot.
  b.add(loft([
    { x: -L, y0: 0.36, y1: 0.78, w0: 0.72, w1: 0.68, r: 0.1 },
    { x: -L + 0.12, y0: 0.24, y1: 0.93, w0: 0.84, w1: 0.8, r: 0.14 },
    { x: -1.5, y0: 0.2, y1: 0.98, w0: W, w1: 0.86, r: 0.16 },
    { x: 0.55, y0: 0.2, y1: 0.95, w0: W, w1: 0.86, r: 0.16 },
    { x: 1.45, y0: 0.2, y1: 0.86, w0: W, w1: 0.82, r: 0.16 },
    { x: L - 0.14, y0: 0.22, y1: 0.7, w0: 0.84, w1: 0.76, r: 0.14 },
    { x: L, y0: 0.3, y1: 0.56, w0: 0.7, w1: 0.64, r: 0.1 }], seg), 'paint');
  // Glasshouse, then the roof skin over it.
  b.add(loft([
    { x: -1.62, y0: 0.9, y1: 0.99, w0: 0.74, w1: 0.72, r: 0.04 },
    { x: -0.95, y0: 0.9, y1: 1.38, w0: 0.8, w1: 0.62, r: 0.08 },
    { x: 0.1, y0: 0.9, y1: 1.4, w0: 0.8, w1: 0.62, r: 0.08 },
    { x: 1.0, y0: 0.88, y1: 0.95, w0: 0.78, w1: 0.72, r: 0.04 }], seg), 'glass');
  b.add(loft([
    { x: -1.08, y0: 1.32, y1: 1.4, w0: 0.6, w1: 0.56, r: 0.03 },
    { x: -0.8, y0: 1.35, y1: 1.445, w0: 0.63, w1: 0.58, r: 0.04 },
    { x: 0.02, y0: 1.36, y1: 1.45, w0: 0.63, w1: 0.58, r: 0.04 },
    { x: 0.24, y0: 1.31, y1: 1.39, w0: 0.61, w1: 0.56, r: 0.03 }], seg), 'paint');
  if (near) {
    b.both(tube([0.95, 0.92, 0.76], [0.2, 1.37, 0.6], 0.035), 'paint');     // pillars
    b.both(tube([-0.35, 0.94, 0.815], [-0.38, 1.38, 0.63], 0.03), 'plastic');
    b.both(tube([-1.55, 0.95, 0.74], [-1.02, 1.37, 0.6], 0.05), 'paint');
    b.both(box(0.16, 0.12, 0.2, 0.72, 1.0, 0.97), 'paint');                 // mirrors
    b.both(box(0.02, 0.09, 0.15, 0.635, 1.0, 0.97), 'chrome');
    b.both(box(0.18, 0.03, 0.03, 0.12, 0.76, 0.895), 'chrome');             // door handles
    b.both(box(0.18, 0.03, 0.03, -0.75, 0.78, 0.895), 'chrome');
    b.both(box(2.1, 0.05, 0.03, -0.1, 0.27, 0.9), 'plastic');               // sill
    b.add(box(0.04, 0.12, 0.44, -L - 0.005, 0.56, 0), 'white');             // plates
    b.add(box(0.04, 0.1, 0.44, L + 0.005, 0.38, 0), 'white');
    b.add(tube([-L - 0.02, 0.28, 0.5], [-L + 0.15, 0.28, 0.5], 0.035), 'chrome');
  }
  b.add(slab(0.1, 0.14, 0.9, L - 0.02, 0.48, 0), 'plastic');                // grille
  b.add(slab(0.14, 0.14, 1.4, L - 0.06, 0.28, 0), 'plastic');
  b.both(slab(0.2, 0.11, 0.34, L - 0.12, 0.62, 0.56), 'head');
  b.both(slab(0.14, 0.12, 0.34, -L + 0.06, 0.78, 0.54), 'tail');
  b.both(slab(0.16, 0.07, 0.09, L - 0.18, 0.55, 0.76), 'right');
  b.both(slab(0.12, 0.09, 0.1, -L + 0.08, 0.68, 0.74), 'right');
  for (const [x, steer] of [[1.32, 2], [-1.33, 1]])
    for (const z of [0.79, -0.79]) wheel(b, { x, y: 0.32, z, r: 0.32, w: 0.21, steer, seg: near ? 18 : 10, spokes: near ? 5 : 3 });
  return onto ?? b.build();
}

function van(near) {
  const b = new Builder(), seg = near ? 3 : 1;
  const L = 2.5, W = 1.0;
  b.add(loft([
    { x: -L, y0: 0.4, y1: 1.84, w0: 0.94, w1: 0.84, r: 0.08 },
    { x: -L + 0.08, y0: 0.3, y1: 1.93, w0: W, w1: 0.9, r: 0.12 },
    { x: 1.0, y0: 0.3, y1: 1.95, w0: W, w1: 0.9, r: 0.14 },
    { x: 1.34, y0: 0.3, y1: 1.82, w0: W, w1: 0.88, r: 0.14 },
    { x: 1.98, y0: 0.3, y1: 1.12, w0: W, w1: 0.9, r: 0.14 },
    { x: L - 0.1, y0: 0.32, y1: 0.94, w0: 0.95, w1: 0.86, r: 0.14 },
    { x: L, y0: 0.4, y1: 0.8, w0: 0.84, w1: 0.76, r: 0.1 }], seg), 'paint');
  // Windscreen and cab windows sit just proud of the skin.
  b.add(loft([
    { x: 1.3, y0: 1.14, y1: 1.8, w0: 0.86, w1: 0.78, r: 0.05 },
    { x: 1.4, y0: 1.12, y1: 1.76, w0: 0.88, w1: 0.8, r: 0.05 },
    { x: 1.99, y0: 1.08, y1: 1.16, w0: 0.86, w1: 0.84, r: 0.03 }], seg), 'glass');
  const pane = new THREE.BufferGeometry();
  const quad = [[1.62, 1.14, 0.972], [0.55, 1.14, 0.972], [0.55, 1.72, 0.927], [1.33, 1.72, 0.927]];
  pane.setAttribute('position', new THREE.Float32BufferAttribute([...quad[0], ...quad[2], ...quad[1], ...quad[0], ...quad[3], ...quad[2]], 3));
  pane.computeVertexNormals();
  b.both(pane, 'glass');
  b.add(box(0.03, 0.5, 1.4, -L - 0.004, 1.42, 0), 'glass');
  if (near) {
    b.add(box(0.04, 1.4, 0.03, -L - 0.01, 1.1, 0), 'plastic');
    b.both(box(2.7, 0.05, 0.03, -0.85, 0.98, 0.985), 'plastic');            // door rail
    b.both(box(0.03, 1.2, 0.02, 0.4, 1.0, 0.985), 'plastic');
    b.both(box(0.14, 0.32, 0.18, 1.55, 1.3, 1.09), 'plastic');
    b.both(box(0.02, 0.26, 0.14, 1.475, 1.3, 1.09), 'chrome');
    b.both(box(2.9, 0.06, 0.05, -0.75, 1.955, 0.7), 'steel');               // roof rack
    for (const x of [-1.8, -0.8, 0.2]) b.add(box(0.05, 0.05, 1.4, x, 1.97, 0), 'steel');
    b.add(box(0.04, 0.12, 0.46, -L - 0.01, 0.62, 0), 'white');
  }
  b.add(slab(0.1, 0.18, 1.1, L - 0.03, 0.68, 0), 'plastic');
  b.add(slab(0.2, 0.2, 1.8, L - 0.1, 0.38, 0), 'plastic');
  b.add(slab(0.16, 0.18, 1.8, -L + 0.06, 0.4, 0), 'plastic');
  b.both(slab(0.2, 0.22, 0.26, L - 0.12, 0.78, 0.76), 'head');
  b.both(slab(0.1, 0.4, 0.13, -L + 0.03, 1.0, 0.86), 'tail');
  b.both(slab(0.1, 0.16, 0.13, -L + 0.03, 1.3, 0.85), 'right');
  b.both(slab(0.16, 0.1, 0.1, L - 0.2, 0.6, 0.9), 'right');
  for (const [x, steer] of [[1.5, 2], [-1.5, 1]])
    for (const z of [0.86, -0.86]) wheel(b, { x, y: 0.36, z, r: 0.36, w: 0.24, steer, seg: near ? 18 : 10, spokes: near ? 6 : 3 });
  return b.build();
}

function bus(near) {
  const b = new Builder(), seg = near ? 3 : 1;
  const L = 5.5, W = 1.25;
  b.add(loft([
    { x: -L, y0: 0.42, y1: 2.72, w0: 1.16, w1: 1.1, r: 0.12 },
    { x: -L + 0.1, y0: 0.34, y1: 2.84, w0: W, w1: 1.2, r: 0.16 },
    { x: L - 0.14, y0: 0.34, y1: 2.86, w0: W, w1: 1.2, r: 0.18 },
    { x: L, y0: 0.42, y1: 2.72, w0: 1.16, w1: 1.1, r: 0.14 }], seg), 'paint');
  b.add(loft([
    { x: -L + 0.2, y0: 0.36, y1: 0.98, w0: 1.262, w1: 1.262, r: 0.03 },
    { x: L - 0.2, y0: 0.36, y1: 0.98, w0: 1.262, w1: 1.262, r: 0.03 }], 1), 'white');
  // A ribbon of side windows, split by posts.
  b.both(box(10.0, 0.98, 0.03, -0.2, 1.98, 1.243), 'glass');
  if (near) for (let x = -5.0; x < 5; x += 1.4) b.both(box(0.07, 1.0, 0.04, x, 1.98, 1.246), 'plastic');
  b.add(loft([
    { x: L - 0.02, y0: 1.12, y1: 2.5, w0: 1.12, w1: 1.08, r: 0.12 },
    { x: L + 0.004, y0: 1.18, y1: 2.44, w0: 1.06, w1: 1.02, r: 0.12 }], seg), 'glass');
  b.add(box(0.03, 0.75, 1.7, -L - 0.004, 2.1, 0), 'glass');
  // Doors on the kerb side (right of travel, +z).
  for (const x of [4.55, -0.6]) {
    b.add(box(1.15, 2.0, 0.03, x, 1.45, 1.262), 'glass');
    if (near) for (const e of [-0.56, 0, 0.56]) b.add(box(0.05, 2.05, 0.04, x + e, 1.45, 1.27), 'plastic');
  }
  b.add(slab(0.06, 0.26, 1.5, L - 0.01, 2.66, 0), { color: 0xffa62b, rough: 0.6, metal: 0, lamp: LAMP.always });   // destination
  b.add(slab(2.2, 0.26, 1.7, -2.6, 2.97, 0), 'white');                                                            // roof air conditioning
  b.add(slab(1.6, 0.22, 1.5, 1.8, 2.95, 0), 'white');
  if (near) {
    for (const x of [-3.1, -2.6, -2.1]) b.add(new THREE.CylinderGeometry(0.2, 0.2, 0.05, 12).translate(x, 3.09, 0), 'plastic');
    b.both(tube([5.35, 2.55, 1.2], [5.52, 2.35, 1.42], 0.025), 'plastic');
    b.both(slab(0.12, 0.42, 0.2, 5.44, 2.1, 1.42), 'plastic');
    b.add(tube([L + 0.01, 1.2, -0.3], [L + 0.03, 1.7, 0.2], 0.012), 'plastic');
    b.add(box(0.04, 0.12, 0.5, -L - 0.01, 0.75, 0), 'white');
    b.add(box(0.05, 0.5, 1.6, -L - 0.004, 1.3, 0), 'plastic');              // engine grille
  }
  b.add(slab(0.16, 0.26, 2.3, L - 0.05, 0.46, 0), 'plastic');
  b.add(slab(0.16, 0.26, 2.3, -L + 0.05, 0.46, 0), 'plastic');
  b.both(slab(0.12, 0.2, 0.36, L - 0.03, 0.78, 0.9), 'head');
  b.both(slab(0.08, 0.34, 0.14, -L + 0.01, 1.0, 1.05), 'tail');
  b.both(slab(0.08, 0.16, 0.14, -L + 0.01, 1.28, 1.05), 'right');
  b.both(slab(0.12, 0.12, 0.14, L - 0.04, 0.92, 1.1), 'right');
  for (const [x, steer] of [[3.0, 2], [-2.8, 1]])
    for (const z of [1.08, -1.08]) wheel(b, { x, y: 0.48, z, r: 0.48, w: 0.3, steer, seg: near ? 20 : 10, spokes: near ? 8 : 4 });
  return b.build();
}

function truck(near) {
  const b = new Builder(), seg = near ? 3 : 1;
  const L = 4.5;
  b.add(box(8.2, 0.2, 0.9, -0.2, 0.72, 0), 'plastic');                      // chassis rails
  // Cab.
  b.add(loft([
    { x: 2.62, y0: 0.55, y1: 2.72, w0: 1.16, w1: 1.12, r: 0.1 },
    { x: 3.6, y0: 0.55, y1: 2.78, w0: 1.2, w1: 1.14, r: 0.16 },
    { x: 4.15, y0: 0.55, y1: 2.62, w0: 1.2, w1: 1.1, r: 0.18 },
    { x: 4.44, y0: 0.55, y1: 1.72, w0: 1.18, w1: 1.14, r: 0.14 },
    { x: L, y0: 0.62, y1: 1.5, w0: 1.1, w1: 1.06, r: 0.12 }], seg), 'paint');
  b.add(loft([
    { x: 4.12, y0: 1.72, y1: 2.5, w0: 1.06, w1: 1.0, r: 0.06 },
    { x: 4.21, y0: 1.7, y1: 2.42, w0: 1.08, w1: 1.0, r: 0.06 },
    { x: 4.46, y0: 1.66, y1: 1.76, w0: 1.06, w1: 1.04, r: 0.03 }], seg), 'glass');
  b.both(box(0.85, 0.62, 0.03, 3.6, 2.02, 1.176), 'glass');
  b.add(loft([                                                              // wind deflector
    { x: 2.7, y0: 2.7, y1: 3.36, w0: 1.0, w1: 0.94, r: 0.08 },
    { x: 3.7, y0: 2.72, y1: 2.84, w0: 1.0, w1: 0.96, r: 0.04 }], seg), 'paint');
  // Box body with ribs.
  b.add(slab(6.9, 2.5, 2.5, -1.05, 2.12, 0, 0.05), 'white');
  b.both(box(6.9, 0.5, 0.02, -1.05, 1.5, 1.245), 'paint');
  if (near) {
    for (let x = -4.3; x <= 2.3; x += 0.55) b.both(box(0.05, 2.4, 0.02, x, 2.12, 1.243), 'steel');
    b.add(box(0.02, 2.3, 0.04, -L - 0.002, 2.1, 0), 'plastic');
    for (const z of [0.3, -0.3]) b.add(tube([-L - 0.02, 1.0, z], [-L - 0.02, 3.2, z], 0.025), 'steel');
    b.both(tube([4.3, 2.5, 1.15], [4.4, 2.4, 1.36], 0.025), 'plastic');
    b.both(slab(0.1, 0.55, 0.2, 4.36, 2.1, 1.36), 'plastic');
    b.both(box(2.4, 0.5, 0.05, -0.6, 0.72, 1.15), 'steel');                 // side guards
    b.add(new THREE.CylinderGeometry(0.28, 0.28, 0.9, 12).rotateZ(Math.PI / 2).translate(1.6, 0.72, -0.85), 'chrome');
    b.add(tube([2.5, 0.8, 0.95], [2.5, 3.1, 0.95], 0.06, 8), 'chrome');
    b.add(box(0.04, 0.12, 0.5, -L - 0.01, 0.62, 0), 'white');
  }
  b.add(slab(0.14, 0.5, 1.7, L - 0.04, 1.2, 0), 'plastic');
  b.add(slab(0.26, 0.3, 2.44, L - 0.13, 0.62, 0), 'steel');
  b.add(slab(0.12, 0.2, 2.3, -L + 0.08, 0.62, 0), 'steel');
  b.both(slab(0.12, 0.2, 0.36, L - 0.05, 0.86, 0.92), 'head');
  b.both(slab(0.1, 0.18, 0.4, -L + 0.03, 0.8, 0.92), 'tail');
  b.both(slab(0.1, 0.18, 0.16, -L + 0.03, 0.8, 0.58), 'right');
  b.both(slab(0.14, 0.12, 0.08, L - 0.2, 1.08, 1.15), 'right');
  for (const [x, steer] of [[3.35, 2], [-1.75, 1], [-2.95, 1]])
    for (const z of [1.05, -1.05]) wheel(b, { x, y: 0.5, z, r: 0.5, w: 0.32, steer, seg: near ? 20 : 10, spokes: near ? 8 : 4 });
  return b.build();
}

function ambulance(near) {
  const b = new Builder(), seg = near ? 3 : 1;
  const L = 2.8, W = 1.02;
  b.add(loft([                                                              // cab
    { x: 0.7, y0: 0.32, y1: 2.0, w0: W, w1: 0.9, r: 0.12 },
    { x: 1.35, y0: 0.32, y1: 1.96, w0: W, w1: 0.88, r: 0.14 },
    { x: 2.1, y0: 0.32, y1: 1.2, w0: W, w1: 0.9, r: 0.14 },
    { x: L - 0.1, y0: 0.34, y1: 1.02, w0: 0.97, w1: 0.88, r: 0.14 },
    { x: L, y0: 0.42, y1: 0.86, w0: 0.86, w1: 0.78, r: 0.1 }], seg), 'white');
  b.add(slab(3.6, 2.05, 2.05, -0.98, 1.42, 0, 0.07), 'white');              // treatment body
  b.add(loft([
    { x: 1.36, y0: 1.22, y1: 1.92, w0: 0.88, w1: 0.8, r: 0.05 },
    { x: 1.46, y0: 1.2, y1: 1.88, w0: 0.9, w1: 0.82, r: 0.05 },
    { x: 2.12, y0: 1.14, y1: 1.22, w0: 0.88, w1: 0.86, r: 0.03 }], seg), 'glass');
  b.both(box(0.75, 0.5, 0.03, 1.25, 1.5, 0.945), 'glass');
  const red = { color: 0xc4161c, rough: 0.5, metal: 0 }, lime = { color: 0xc6e01e, rough: 0.5, metal: 0 };
  b.both(box(3.5, 0.26, 0.02, -0.98, 1.06, 1.028), red);
  if (near) {
    for (let k = 0; k < 9; k++) b.both(box(0.2, 0.2, 0.02, -2.58 + k * 0.4, 0.78, 1.028), k % 2 ? lime : red);
    for (const z of [1.03, -1.03]) { b.add(box(0.56, 0.17, 0.02, -1.5, 1.75, z), red); b.add(box(0.17, 0.56, 0.02, -1.5, 1.75, z), red); }
    b.both(box(0.14, 0.3, 0.18, 1.75, 1.4, 1.1), 'plastic');
    b.add(box(0.03, 0.55, 0.6, -L + 0.0, 1.85, 0.45), 'glass');
    b.add(box(0.03, 0.55, 0.6, -L + 0.0, 1.85, -0.45), 'glass');
    b.add(box(0.03, 1.7, 0.03, -L - 0.002, 1.4, 0), 'plastic');
  }
  b.add(slab(0.34, 0.07, 1.5, 1.02, 2.04, 0), 'plastic');                   // light bar
  const lamp = (color, channel) => ({ color, rough: 0.2, metal: 0.1, lamp: channel });
  b.add(slab(0.28, 0.17, 0.62, 1.02, 2.15, -0.4), lamp(0x7a0f14, LAMP.red));
  b.add(slab(0.28, 0.17, 0.62, 1.02, 2.15, 0.4), lamp(0x12307a, LAMP.blue));
  b.both(slab(0.1, 0.13, 0.3, -L + 0.02, 2.36, 0.75), lamp(0x7a0f14, LAMP.red));
  b.add(slab(0.06, 0.1, 0.24, L - 0.0, 0.72, 0.3), lamp(0x12307a, LAMP.blue));
  b.add(slab(0.06, 0.1, 0.24, L - 0.0, 0.72, -0.3), lamp(0x7a0f14, LAMP.red));
  b.add(slab(0.2, 0.2, 1.9, L - 0.1, 0.4, 0), 'plastic');
  b.add(slab(0.16, 0.18, 1.9, -L + 0.06, 0.44, 0), 'plastic');
  b.both(slab(0.2, 0.22, 0.28, L - 0.14, 0.82, 0.76), 'head');
  b.both(slab(0.1, 0.34, 0.13, -L + 0.02, 0.95, 0.9), 'tail');
  b.both(slab(0.1, 0.16, 0.13, -L + 0.02, 1.22, 0.9), 'right');
  b.both(slab(0.16, 0.1, 0.1, L - 0.22, 0.64, 0.92), 'right');
  for (const [x, steer] of [[1.75, 2], [-1.55, 1]])
    for (const z of [0.87, -0.87]) wheel(b, { x, y: 0.38, z, r: 0.38, w: 0.25, steer, seg: near ? 18 : 10, spokes: near ? 6 : 3 });
  return b.build();
}

function motorbike(near) {
  const b = new Builder(), seg = near ? 3 : 1;
  wheel(b, { x: 0.68, y: 0.29, z: 0, r: 0.29, w: 0.1, steer: 2, seg: near ? 16 : 9, spokes: near ? 6 : 3, thin: true });
  wheel(b, { x: -0.67, y: 0.29, z: 0, r: 0.29, w: 0.12, steer: 1, seg: near ? 16 : 9, spokes: near ? 6 : 3, thin: true });
  // Step-through frame: leg shield, floor, tail.
  b.add(loft([
    { x: -0.92, y0: 0.62, y1: 0.76, w0: 0.08, w1: 0.07, r: 0.04 },
    { x: -0.6, y0: 0.45, y1: 0.8, w0: 0.16, w1: 0.13, r: 0.06 },
    { x: -0.15, y0: 0.36, y1: 0.74, w0: 0.17, w1: 0.13, r: 0.06 },
    { x: 0.1, y0: 0.28, y1: 0.46, w0: 0.17, w1: 0.15, r: 0.05 },
    { x: 0.34, y0: 0.28, y1: 0.42, w0: 0.17, w1: 0.15, r: 0.05 }], seg), 'paint');
  b.add(loft([
    { x: 0.3, y0: 0.32, y1: 0.62, w0: 0.2, w1: 0.2, r: 0.04 },
    { x: 0.42, y0: 0.42, y1: 0.92, w0: 0.21, w1: 0.17, r: 0.05 },
    { x: 0.56, y0: 0.6, y1: 0.98, w0: 0.12, w1: 0.1, r: 0.04 }], seg), 'paint');
  b.add(loft([
    { x: -0.78, y0: 0.77, y1: 0.86, w0: 0.11, w1: 0.09, r: 0.03 },
    { x: -0.4, y0: 0.74, y1: 0.85, w0: 0.14, w1: 0.12, r: 0.04 },
    { x: 0.02, y0: 0.7, y1: 0.79, w0: 0.11, w1: 0.09, r: 0.03 }], seg), 'plastic');                                // saddle
  const front = { x: 0.68, y: 0.29, z: 0, steer: 3 };                       // turns with the bars, does not spin
  b.both(tube([0.68, 0.29, 0.075], [0.5, 0.9, 0.07], 0.022), 'chrome', { wheel: front });
  b.add(slab(0.4, 0.05, 0.13, 0.7, 0.6, 0), 'paint', { wheel: front });
  b.both(tube([0.46, 1.02, 0.02], [0.36, 1.04, 0.33], 0.017), 'plastic', { wheel: front });
  b.add(slab(0.14, 0.14, 0.18, 0.55, 0.95, 0), 'head', { wheel: front });
  b.add(slab(0.06, 0.08, 0.16, -0.94, 0.72, 0), 'tail');
  b.both(slab(0.05, 0.05, 0.07, -0.9, 0.66, 0.13), 'right');
  b.both(slab(0.05, 0.05, 0.07, 0.6, 0.86, 0.14), 'right', { wheel: front });
  if (near) {
    b.both(tube([0.4, 1.04, 0.25], [0.42, 1.24, 0.31], 0.01), 'plastic', { wheel: front });
    b.both(slab(0.03, 0.09, 0.13, 0.42, 1.28, 0.31), 'plastic', { wheel: front });
    b.add(tube([-0.1, 0.27, 0.17], [-0.75, 0.33, 0.19], 0.045, 8), 'chrome');
    b.add(box(0.02, 0.14, 0.18, -0.97, 0.55, 0), 'white');
  }
  // Rider: the seed picks clothes and helmet in the shader (paint share 2 and 3).
  const cloth = { color: 0xffffff, rough: 0.9, metal: 0, paint: 2 }, lid = { color: 0xffffff, rough: 0.25, metal: 0.1, paint: 3 };
  const jeans = { color: 0x2a3446, rough: 0.95, metal: 0 };
  b.add(loft([
    { x: -0.02, y0: 0.8, y1: 1.32, w0: 0.16, w1: 0.2, r: 0.09 },
    { x: 0.12, y0: 0.84, y1: 1.36, w0: 0.16, w1: 0.2, r: 0.09 }], seg).translate(-0.34, 0, 0), cloth);
  b.both(tube([-0.22, 0.86, 0.1], [0.14, 0.78, 0.16], 0.075, near ? 8 : 5), jeans);
  b.both(tube([0.14, 0.78, 0.16], [0.16, 0.46, 0.16], 0.06, near ? 8 : 5), jeans);
  b.both(slab(0.24, 0.08, 0.1, 0.2, 0.46, 0.16), 'plastic');
  b.both(tube([-0.24, 1.26, 0.2], [0.04, 1.04, 0.27], 0.05, near ? 8 : 5), cloth);
  b.both(tube([0.04, 1.04, 0.27], [0.36, 1.05, 0.27], 0.04, near ? 8 : 5), cloth);
  b.add(new THREE.SphereGeometry(0.13, near ? 14 : 7, near ? 10 : 5).scale(1.08, 1, 0.95).translate(-0.24, 1.49 - 0.02, 0), lid);
  b.add(slab(0.05, 0.1, 0.17, -0.12, 1.47, 0), 'glass');
  return b.build();
}

export const MODELS = [motorbike, (near) => car(near), van, bus, truck, ambulance, police];
export const WHEEL_RADIUS = [0.29, 0.32, 0.36, 0.48, 0.5, 0.38, 0.32];

// -------------------------------------------------------------- material ----

// Shared by every vehicle material: driven once per frame.
export const uniforms = {
  uClock: { value: 0 },      // seconds, for flashing
  uNight: { value: 0 },      // 0 day .. 1 night: head and tail lamps
  uHeat: { value: 0 },       // 1 paints vehicles by speed
};

const VERTEX_HEAD = /* glsl */`
attribute vec4 aMat; attribute vec4 aWheel;
attribute vec4 aLamps;   // brake, left, right, siren
attribute vec4 aMotion;  // wheel angle, steering, speed ratio, seed
attribute float aGone;   // 0 here .. 1 left the scene
varying float vGone; varying vec4 vMat; varying vec4 vLamps; varying vec2 vMotion;
vec3 seedColor(float s) { return clamp(abs(fract(s + vec3(0.0, 0.67, 0.33)) * 6.0 - 3.0) - 1.0, 0.0, 1.0); }
void turnWheel(inout vec3 p, bool point) {
  if (aWheel.w < 0.5) return;
  vec3 q = point ? p - aWheel.xyz : p;
  if (aWheel.w < 2.5) { float a = aMotion.x, c = cos(a), s = sin(a); q.xy = vec2(c * q.x + s * q.y, -s * q.x + c * q.y); }
  if (aWheel.w > 1.5) { float a = aMotion.y, c = cos(a), s = sin(a); q.xz = vec2(c * q.x + s * q.z, -s * q.x + c * q.z); }
  p = point ? q + aWheel.xyz : q;
}
`;

export function vehicleMaterial() {
  const m = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 1, metalness: 1 });
  m.onBeforeCompile = (sh) => {
    Object.assign(sh.uniforms, uniforms);
    sh.vertexShader = sh.vertexShader
      .replace('#include <common>', '#include <common>\n' + VERTEX_HEAD)
      .replace('#include <beginnormal_vertex>', '#include <beginnormal_vertex>\nturnWheel(objectNormal, false);')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nturnWheel(transformed, true);')
      .replace('#include <color_vertex>', /* glsl */`
        vColor = vec4(color, 1.0);
        if (aMat.z > 2.5) vColor.rgb = mix(vec3(0.9), seedColor(aMotion.w * 7.0), step(0.45, fract(aMotion.w * 13.0))) * 0.9 + 0.04;
        else if (aMat.z > 1.5) vColor.rgb = mix(vec3(fract(aMotion.w * 5.0) * 0.6 + 0.08), seedColor(aMotion.w * 3.0) * 0.45 + 0.05, step(0.35, fract(aMotion.w * 17.0)));
        else if (aMat.z > 0.5) vColor.rgb *= instanceColor.rgb;
        vMat = aMat; vLamps = aLamps; vMotion = aMotion.zw; vGone = aGone;`);
    sh.fragmentShader = sh.fragmentShader
      .replace('#include <common>', /* glsl */`#include <common>
        uniform float uClock, uNight, uHeat;
        varying vec4 vMat; varying vec4 vLamps; varying vec2 vMotion; varying float vGone;
        vec3 heat(float k) {
          return k < 0.5 ? mix(vec3(0.85, 0.05, 0.05), vec3(0.95, 0.7, 0.05), k * 2.0) : mix(vec3(0.95, 0.7, 0.05), vec3(0.08, 0.75, 0.25), k * 2.0 - 1.0);
        }`)
      .replace('#include <color_fragment>', `#include <color_fragment>
        // Dissolves in a fine grain where the road leaves the map.
        if (vGone > 0.0 && fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715)))) < vGone) discard;
        if (uHeat > 0.5 && vMat.w < 0.5) diffuseColor.rgb = mix(heat(clamp(vMotion.x, 0.0, 1.0)), diffuseColor.rgb, 0.15);`)
      .replace('#include <roughnessmap_fragment>', 'float roughnessFactor = vMat.x;')
      .replace('#include <metalnessmap_fragment>', 'float metalnessFactor = vMat.y;')
      .replace('#include <emissivemap_fragment>', /* glsl */`#include <emissivemap_fragment>
        {
          // Street lamps overhead: a warm light on whatever faces up.
          totalEmissiveRadiance += diffuseColor.rgb * vec3(1.0, 0.76, 0.5) * uNight * (0.10 + 0.22 * max(0.0, dot(normal, viewMatrix[1].xyz)));
          float ch = floor(vMat.w + 0.5);
          float blink = step(0.5, fract(uClock * 1.4 + vMotion.y));
          // Two quick flashes a side, then the other side.
          float beat = fract(uClock * 1.7 + vMotion.y), pulse = step(0.35, fract(beat * 4.0));
          if (ch == 1.0) totalEmissiveRadiance += vec3(1.0, 0.95, 0.82) * (0.08 + 1.6 * uNight);
          else if (ch == 2.0) totalEmissiveRadiance += vec3(1.0, 0.02, 0.015) * (0.35 * uNight + 1.5 * vLamps.x);
          else if (ch == 3.0) totalEmissiveRadiance += vec3(1.0, 0.34, 0.0) * 1.7 * vLamps.y * blink;
          else if (ch == 4.0) totalEmissiveRadiance += vec3(1.0, 0.34, 0.0) * 1.7 * vLamps.z * blink;
          else if (ch == 5.0) totalEmissiveRadiance += vec3(1.0, 0.02, 0.05) * 2.2 * vLamps.w * step(beat, 0.5) * pulse;
          else if (ch == 6.0) totalEmissiveRadiance += vec3(0.05, 0.2, 1.0) * 2.4 * vLamps.w * step(0.5, beat) * pulse;
          else if (ch == 7.0) totalEmissiveRadiance += vec3(1.0, 0.5, 0.1) * (0.25 + 0.9 * uNight);
        }`);
  };
  m.customProgramCacheKey = () => 'vehicle';
  return m;
}

// Soft pools of light on the road: headlamps, brake glow, sirens. One additive quad each.
function poolMesh(capacity) {
  const g = new THREE.PlaneGeometry(1, 1).rotateX(-Math.PI / 2);
  const m = new THREE.ShaderMaterial({
    transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, uniforms: { uClock: uniforms.uClock },
    polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4,
    vertexShader: /* glsl */`
      attribute vec3 aTint; attribute vec2 aKind; varying vec2 vUv; varying vec3 vTint; varying vec2 vKind;
      void main() { vUv = uv * 2.0 - 1.0; vTint = aTint; vKind = aKind; gl_Position = projectionMatrix * modelViewMatrix * instanceMatrix * vec4(position, 1.0); }`,
    fragmentShader: /* glsl */`
      uniform float uClock; varying vec2 vUv; varying vec3 vTint; varying vec2 vKind;
      void main() {
        float a; vec3 c = vTint;
        if (vKind.x < 0.5) {                     // headlamp cone, widening away from the car
          float x = vUv.x * 0.5 + 0.5, w = 0.25 + 0.75 * x;
          a = smoothstep(1.0, 0.0, abs(vUv.y) / w) * smoothstep(0.0, 0.12, x) * pow(1.0 - x, 1.4);
        } else {
          a = pow(max(0.0, 1.0 - length(vUv)), 2.0);
          if (vKind.x > 1.5) {                   // siren: the same beat as the light bar
            float beat = fract(uClock * 1.7 + vKind.y), pulse = step(0.35, fract(beat * 4.0));
            c = beat < 0.5 ? vec3(1.0, 0.05, 0.08) : vec3(0.1, 0.25, 1.0); a *= pulse * vTint.r;
          }
        }
        gl_FragColor = vec4(c * a, 1.0);
      }`,
  });
  const mesh = new THREE.InstancedMesh(g, m, capacity);
  g.setAttribute('aTint', new THREE.InstancedBufferAttribute(new Float32Array(capacity * 3), 3));
  g.setAttribute('aKind', new THREE.InstancedBufferAttribute(new Float32Array(capacity * 2), 2));
  mesh.frustumCulled = false;
  mesh.renderOrder = 3;
  return mesh;
}

// ----------------------------------------------------------------- fleet ----

export class Fleet {
  constructor(capacity = 1200) {
    this.group = new THREE.Group();
    this.capacity = capacity;
    this.material = vehicleMaterial();
    this.meshes = MODELS.map((model) => [this.mesh(model(true), true), this.mesh(model(false), false)]);
    this.pools = poolMesh(capacity * 2);
    this.smoke = smokeMesh(60 * PUFFS);
    this.group.add(this.pools, this.smoke);
    this.spin = new Map();     // id -> wheel angle
    this.farAt = 70;           // metres; the plain version takes over from here
    this.m4 = new THREE.Matrix4();
    this.q = new THREE.Quaternion();
    this.e = new THREE.Euler(0, 0, 0, 'YZX');
    this.color = new THREE.Color();
    this.showSmoke = true;
    this.ends = [];            // {x, y}: where vehicles appear and leave in the open
  }

  // How far a vehicle has dissolved: all there 13 m from the end of its road, gone at the end.
  gone(x, y) {
    let near = 13;
    for (const e of this.ends) { const dx = e.x - x, dy = e.y - y; if (dx * dx + dy * dy < near * near) near = Math.sqrt(dx * dx + dy * dy); }
    return 1 - Math.max(0, near - 2.5) / 10.5;
  }

  mesh(geometry, near) {
    const n = this.capacity;
    const mesh = new THREE.InstancedMesh(geometry, this.material, n);
    for (const name of ['aLamps', 'aMotion'])
      geometry.setAttribute(name, new THREE.InstancedBufferAttribute(new Float32Array(n * 4), 4).setUsage(THREE.DynamicDrawUsage));
    geometry.setAttribute('aGone', new THREE.InstancedBufferAttribute(new Float32Array(n), 1).setUsage(THREE.DynamicDrawUsage));
    mesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    mesh.instanceColor = new THREE.InstancedBufferAttribute(new Float32Array(n * 3), 3).setUsage(THREE.DynamicDrawUsage);
    mesh.castShadow = true;
    mesh.receiveShadow = near;
    mesh.frustumCulled = false;
    mesh.count = 0;
    this.group.add(mesh);
    return mesh;
  }

  // `cars`: the blended frame from Playback. `simDt`: simulated seconds since the last call.
  update(cars, simDt, eye, { night, rain, hide = 0 }) {
    const { m4, q, e, color } = this;
    for (const pair of this.meshes) for (const m of pair) m.count = 0;
    let pools = 0, puffs = 0;
    const far2 = this.farAt * this.farAt;
    const beams = Math.max(night, rain ? 0.35 : 0);
    const seen = new Set();
    const p = new THREE.Vector3(), one = new THREE.Vector3(1, 1, 1);
    for (let i = 0; i < cars.count && i < this.capacity; i++) {
      const f = cars.f, o = i * F.n, cls = cars.cls[i], id = cars.id[i], flags = cars.flags[i];
      const v = f[o + F.v], seed = f[o + F.paint], yaw = f[o + F.yaw];
      const turned = (this.spin.get(id) ?? seed * 6) + (v * simDt) / WHEEL_RADIUS[cls];
      this.spin.set(id, turned % (Math.PI * 200));
      seen.add(id);
      p.set(f[o + F.x], f[o + F.z], -f[o + F.y]);
      const dx = p.x - eye.x, dy = p.y - eye.y, dz = p.z - eye.z, d2 = dx * dx + dy * dy + dz * dz;
      e.set(f[o + F.roll], yaw, f[o + F.pitch]);
      m4.compose(p, q.setFromEuler(e), one);

      if (id !== hide) {
        const mesh = this.meshes[cls][d2 > far2 ? 1 : 0], k = mesh.count++;
        m4.toArray(mesh.instanceMatrix.array, k * 16);
        const hex = cls === 0 ? pick(BIKE_PAINTS, seed) : cls === 3 ? pick(BUS_PAINTS, seed) : cls === 4 ? pick(TRUCK_PAINTS, seed) : cls >= 5 ? 0xffffff : pick(PAINTS, seed);
        color.setHex(hex).toArray(mesh.instanceColor.array, k * 3);
        const lamps = mesh.geometry.attributes.aLamps.array, motion = mesh.geometry.attributes.aMotion.array;
        mesh.geometry.attributes.aGone.array[k] = this.ends.length ? this.gone(f[o + F.x], f[o + F.y]) : 0;
        const hazard = flags & FLAG.hazard ? 1 : 0;
        lamps[k * 4] = flags & FLAG.brake ? 1 : 0;
        lamps[k * 4 + 1] = hazard || (flags & FLAG.left ? 1 : 0);
        lamps[k * 4 + 2] = hazard || (flags & FLAG.right ? 1 : 0);
        lamps[k * 4 + 3] = flags & FLAG.siren && !(flags & FLAG.stalled) ? 1 : 0;
        motion[k * 4] = turned % (Math.PI * 2);
        motion[k * 4 + 1] = Math.max(-0.7, Math.min(0.7, f[o + F.steer]));
        motion[k * 4 + 2] = v / 13;
        motion[k * 4 + 3] = seed;
      }

      if (d2 < 260 * 260) {
        const fx = Math.cos(yaw), fz = -Math.sin(yaw), half = [1, 2.2, 2.5, 5.5, 4.5, 2.8, 2.2][cls], wide = [0.8, 2, 2.2, 2.6, 2.6, 2.2, 2][cls];
        const pool = (kind, ahead, length, width, r, g, bl) => {
          if (pools >= this.pools.instanceMatrix.count) return;
          e.set(0, yaw, f[o + F.pitch]);
          const c = this.pools;
          m4.compose(p.clone().add(new THREE.Vector3(fx * ahead, 0.05, fz * ahead)), q.setFromEuler(e), new THREE.Vector3(length, 1, width));
          m4.toArray(c.instanceMatrix.array, pools * 16);
          c.geometry.attributes.aTint.array.set([r, g, bl], pools * 3);
          c.geometry.attributes.aKind.array.set([kind, seed], pools * 2);
          pools++;
        };
        if (beams > 0.05) pool(0, half + 7.5, 15, cls === 0 ? 4 : 7, 0.55 * beams, 0.5 * beams, 0.38 * beams);
        if (flags & FLAG.brake && beams > 0.05) pool(1, -half - 0.8, 3.6, wide * 1.8, 0.5 * beams, 0.02, 0.02);
        if (flags & FLAG.siren && !(flags & FLAG.stalled)) pool(2, 0, 17, 17, 0.35 + 0.75 * beams, 0, 0);
        if (this.showSmoke && flags & (FLAG.stalled | FLAG.crashed) && puffs + PUFFS <= this.smoke.instanceMatrix.count) {
          const nose = cls === 0 ? 0 : half - 0.15, high = [0.6, 0.85, 0.95, 0.9, 1.3, 1.0, 0.85][cls];
          for (let k = 0; k < PUFFS; k++, puffs++) {
            m4.makeTranslation(p.x + fx * nose, p.y + high, p.z + fz * nose);
            m4.toArray(this.smoke.instanceMatrix.array, puffs * 16);
            this.smoke.geometry.attributes.aPhase.array[puffs] = k / PUFFS + seed;
          }
        }
      }
    }
    for (const id of this.spin.keys()) if (!seen.has(id)) this.spin.delete(id);
    for (const pair of this.meshes) for (const m of pair) {
      m.visible = m.count > 0;
      if (!m.count) continue;
      for (const a of [m.instanceMatrix, m.instanceColor, m.geometry.attributes.aLamps, m.geometry.attributes.aMotion, m.geometry.attributes.aGone]) {
        a.clearUpdateRanges();
        a.addUpdateRange(0, m.count * a.itemSize);
        a.needsUpdate = true;
      }
    }
    this.pools.count = pools;
    this.pools.instanceMatrix.needsUpdate = this.pools.geometry.attributes.aTint.needsUpdate = this.pools.geometry.attributes.aKind.needsUpdate = true;
    this.smoke.count = puffs;
    this.smoke.instanceMatrix.needsUpdate = this.smoke.geometry.attributes.aPhase.needsUpdate = true;
  }
}

// Smoke from a breakdown: billboards that rise, spread and thin out.
const PUFFS = 14;
function smokeMesh(capacity) {
  const g = new THREE.PlaneGeometry(1, 1);
  g.setAttribute('aPhase', new THREE.InstancedBufferAttribute(new Float32Array(capacity), 1));
  const m = new THREE.ShaderMaterial({
    transparent: true, depthWrite: false, uniforms: { uClock: uniforms.uClock, uNight: uniforms.uNight },
    vertexShader: /* glsl */`
      attribute float aPhase; uniform float uClock; varying vec2 vUv; varying float vAge;
      void main() {
        float t = fract(uClock * 0.2 + aPhase); vUv = uv * 2.0 - 1.0; vAge = t;
        vec4 at = instanceMatrix * vec4((sin(aPhase * 40.0 + t * 3.0) * 0.5 + 1.1) * t, t * 6.0 - t * t * 1.6, (cos(aPhase * 25.0) * 0.5 + 0.5) * t, 1.0);
        vec4 mv = modelViewMatrix * at; mv.xy += position.xy * (0.5 + 3.4 * t); gl_Position = projectionMatrix * mv;
      }`,
    fragmentShader: /* glsl */`
      uniform float uNight; varying vec2 vUv; varying float vAge;
      void main() {
        float a = smoothstep(1.0, 0.15, length(vUv)) * 0.8 * smoothstep(0.0, 0.08, vAge) * (1.0 - vAge) * (1.0 - vAge * 0.4);
        gl_FragColor = vec4(vec3(mix(0.2 + 0.35 * vAge, 0.12, uNight)), a);
      }`,
  });
  const mesh = new THREE.InstancedMesh(g, m, capacity);
  mesh.frustumCulled = false;
  mesh.renderOrder = 5;
  return mesh;
}
