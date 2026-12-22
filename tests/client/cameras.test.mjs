// The flight model and the camera changes, without a browser.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from '../../web_3d/vendor/three/three.module.js';
import { EYE, Rig, direction } from '../../web_3d/player_ux/cameras.js';
import { Input, KEYS } from '../../web_3d/player_ux/input.js';

const make = () => { const r = new Rig(new THREE.PerspectiveCamera(60, 1.6, 0.1, 1000)); r.goTo(new THREE.Vector3(0, 30, 60), new THREE.Vector3(0, 0, 0), 0); r.update(1 / 60, new Set()); return r; };
const run = (r, seconds, held = [], ride = null, hz = 60) => { for (let i = 0; i < Math.round(seconds * hz); i++) r.update(1 / hz, new Set(held), ride); };
const facing = (r) => r.camera.getWorldDirection(new THREE.Vector3());
// The point of the ground plane at a place on the screen.
const seen = (r, at) => { const p = new THREE.Vector3(), c = new THREE.Raycaster(); r.camera.updateMatrixWorld(); c.setFromCamera(new THREE.Vector2(at.x, at.y), r.camera); return c.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 1, 0), 0), p); };
const car = (over = {}) => ({ x: 10, y: 5, z: 0, yaw: 0, pitch: 0, roll: 0, cls: 1, length: 4.4, height: 1.45, ...over });

test('W flies along the line of sight, D to its right, Space straight up', () => {
  let r = make(), d = facing(r), a = r.pos.clone();
  run(r, 0.8, ['forward']);
  assert.ok(r.pos.clone().sub(a).normalize().dot(d) > 0.999);
  r = make(); a = r.pos.clone();
  run(r, 0.5, ['right']);
  const m = r.pos.clone().sub(a).normalize();
  assert.ok(Math.abs(m.dot(d)) < 1e-6 && Math.abs(m.y) < 1e-9);
  assert.ok(m.dot(new THREE.Vector3().crossVectors(d, new THREE.Vector3(0, 1, 0)).normalize()) > 0.999);
  r = make(); a = r.pos.clone();
  run(r, 0.5, ['up']);
  assert.ok(r.pos.y > a.y + 3 && Math.abs(r.pos.x - a.x) < 1e-9);
});

test('cruise speed, turbo, and coming to rest', () => {
  const r = make();
  r.speed = 20;
  run(r, 2, ['right']);
  assert.ok(Math.abs(r.vel.length() - 20) < 0.1);
  run(r, 2, ['right', 'turbo']);
  assert.ok(Math.abs(r.vel.length() - 60) < 0.3);
  run(r, 1);
  assert.ok(r.vel.length() < 0.05);
  r.wheel(100); assert.equal(r.speed, 80);
  r.wheel(-100); assert.equal(r.speed, 3);
});

test('flight does not depend on the frame rate', () => {
  const ends = [30, 60, 144, 240].map((hz) => { const r = make(); run(r, 1, ['right'], null, hz); run(r, 0.5, [], null, hz); return r.pos.x; });
  for (const x of ends) assert.ok(Math.abs(x - ends[0]) < 0.02, ends.join(' '));
});

test('never goes below eye height, hills included', () => {
  const r = make();
  r.groundAt = (x) => (x > 20 ? 4.5 : 0);
  r.look(0, 2000);
  run(r, 20, ['forward', 'turbo']);
  assert.ok(Math.abs(r.camera.position.y - EYE) < 1e-6);
  r.pitch = 0; r.yaw = 0;
  run(r, 5, ['forward']);
  assert.ok(r.camera.position.x > 25 && r.camera.position.y >= 4.5 + EYE - 1e-6);
});

const jumps = (r, change, seconds, held, ride) => {      // largest move and turn in one frame while something changes
  let p = r.camera.position.clone(), q = r.camera.quaternion.clone(), far = 0, turn = 0;
  change();
  for (let i = 0; i < seconds * 60; i++) {
    r.update(1 / 60, new Set(held), ride);
    far = Math.max(far, p.distanceTo(r.camera.position)); turn = Math.max(turn, q.angleTo(r.camera.quaternion));
    p = r.camera.position.clone(); q = r.camera.quaternion.clone();
  }
  return { far, turn };
};

test('leaving chase or driver view with W does not jump', () => {
  for (const mode of ['chase', 'pov']) {
    const r = make(), ride = car();
    r.setMode(mode);
    run(r, 1.5, [], ride);
    const j = jumps(r, () => {}, 0.1, ['forward'], ride);
    assert.equal(r.mode, 'fly');
    assert.ok(j.far < 0.25 && j.turn < 0.01, `${mode}: ${j.far} m, ${j.turn} rad`);
  }
});

test('changing mode is a slide, not a cut', () => {
  const r = make(), ride = car();
  for (const mode of ['orbit', 'fly', 'chase', 'pov', 'chase', 'orbit', 'fly']) {
    const from = r.camera.position.clone(), j = jumps(r, () => r.setMode(mode), 0.6, [], ride), all = from.distanceTo(r.camera.position);
    assert.ok(j.far <= 0.12 * all + 0.2, `${mode}: ${j.far} of ${all} m in one frame`);
  }
});

test('a vehicle that leaves hands over to free flight', () => {
  const r = make();
  r.setMode('chase');
  run(r, 1, [], car());
  const p = r.camera.position.clone();
  assert.equal(r.update(1 / 60, new Set(), null), false);
  assert.equal(r.mode, 'fly');
  assert.ok(p.distanceTo(r.camera.position) < 1e-6);
});

test('chase stays behind, driver looks ahead', () => {
  const r = make(), ride = car({ yaw: Math.PI / 2 });
  r.setMode('chase'); run(r, 3, [], ride);
  assert.ok(r.camera.position.z > -ride.y + 4, 'south of a car driving north');
  r.setMode('pov'); run(r, 1, [], ride);
  assert.ok(facing(r).dot(new THREE.Vector3(0, 0, -1)) > 0.99);
});

test('orbit keeps its pitch limits and zooms towards the cursor', () => {
  const r = make();
  r.setMode('orbit'); run(r, 1);
  const angle = () => Math.asin(-facing(r).y) * 180 / Math.PI;
  r.look(0, 5000); run(r, 1); assert.ok(angle() <= 89.01 && angle() > 88);
  r.look(0, -5000); run(r, 1); assert.ok(angle() >= 14.99 && angle() < 16);
  r.look(0, 700); run(r, 1);
  const cursor = { x: 0.5, y: -0.3 }, p = seen(r, cursor), far = r.orbit.dist;
  r.wheel(4, cursor); run(r, 2);
  assert.ok(r.orbit.dist < 0.6 * far && seen(r, cursor).distanceTo(p) < 0.01);
});

test('orbit: a drag takes the ground along, the keys go the way they say', () => {
  const r = make();
  r.setMode('orbit');
  r.look(130, 40); run(r, 2);                    // some odd angle
  const from = { x: -0.2, y: 0.1 }, to = { x: 0.35, y: -0.25 }, p = seen(r, from);
  r.pan(from, to); run(r, 2);
  assert.ok(seen(r, to).distanceTo(p) < 0.01);
  for (const [key, x, y] of [['right', 1, 0], ['left', -1, 0], ['forward', 0, 1], ['back', 0, -1]]) {
    const q = r.orbit.at.clone();
    run(r, 0.3, [key]); run(r, 1);
    const now = r.orbit.at.clone().project(r.camera), was = q.project(r.camera);       // what we left behind moves the other way
    assert.ok((now.x - was.x) * x + (now.y - was.y) * y > 0.05, key);
  }
});

test('bookmarks take half a second and arrive exactly', () => {
  const r = make(), eye = new THREE.Vector3(80, 50, -20), to = new THREE.Vector3(0, 0, 0);
  r.goTo(eye, to);
  run(r, 0.25); assert.ok(r.camera.position.distanceTo(eye) > 5);
  run(r, 0.3); assert.ok(r.camera.position.distanceTo(eye) < 1e-6);
  assert.ok(facing(r).dot(to.clone().sub(eye).normalize()) > 0.99999);
});

test('direction uses the yaw of the simulation', () => {
  assert.ok(direction(Math.PI / 2, 0).distanceTo(new THREE.Vector3(0, 0, -1)) < 1e-9);
});

// ---- keys

const page = () => {
  const on = {}, body = { tagName: 'BODY' };
  const add = (t, f) => { (on[t] ??= []).push(f); };
  const doc = { body, activeElement: body, addEventListener: add, fullscreenElement: null }, acts = [];
  const input = new Input({ document: doc, addEventListener: add }, (a, b) => acts.push(b === undefined ? a : `${a}:${b}`));
  const fire = (t, e = {}) => { const ev = { ctrlKey: false, shiftKey: false, altKey: false, metaKey: false, repeat: false, prevented: false, preventDefault() { ev.prevented = true; }, ...e }; on[t].forEach((f) => f(ev)); return ev; };
  return { doc, acts, input, fire };
};

test('keys are dead while a field has focus, and alive again after', () => {
  const p = page();
  p.fire('keydown', { code: 'KeyW' });
  assert.ok(p.input.held.has('forward'));
  const field = { tagName: 'INPUT', blur() { p.doc.activeElement = p.doc.body; } };
  p.doc.activeElement = field;
  p.fire('focusin', { target: field });
  assert.equal(p.input.held.size, 0, 'a held key is let go when a field takes over');
  for (const code of ['KeyW', 'KeyR', 'KeyX', 'Digit1', 'Space', 'Delete']) assert.equal(p.fire('keydown', { code }).prevented, false, code);
  assert.equal(p.input.held.size + p.acts.length, 0);
  p.fire('keydown', { code: 'Escape' });
  p.fire('keydown', { code: 'KeyR' });
  assert.deepEqual(p.acts, ['reset']);
});

test('losing the window releases every key', () => {
  const p = page();
  p.fire('keydown', { code: 'KeyW' }); p.fire('keydown', { code: 'ShiftLeft' });
  p.fire('blur');
  assert.equal(p.input.held.size, 0);
});

test('undo, redo and plain letters do not get in each other\'s way', () => {
  const p = page();
  p.fire('keydown', { code: 'KeyZ' });
  p.fire('keydown', { code: 'KeyZ', ctrlKey: true });
  p.fire('keydown', { code: 'KeyY', ctrlKey: true });
  p.fire('keydown', { code: 'KeyZ', ctrlKey: true, shiftKey: true });
  assert.deepEqual(p.acts, ['tool:zone', 'undo', 'redo', 'redo']);
  assert.equal(p.fire('keydown', { code: 'KeyR', ctrlKey: true }).prevented, false, 'Ctrl+R still reloads the page');
  p.fire('keydown', { code: 'KeyW', ctrlKey: true });
  assert.equal(p.input.held.size, 0);
});

test('a held action key fires once; stepping repeats', () => {
  const p = page();
  for (const repeat of [false, true, true]) { p.fire('keydown', { code: 'KeyK', repeat }); p.fire('keydown', { code: 'Period', repeat }); }
  assert.deepEqual(p.acts, ['pause', 'step', 'step', 'step']);
});

test('no key is bound twice', () => {
  const seen = new Set();
  for (const k of KEYS) for (const c of k.codes ?? []) { const id = `${c}${k.ctrl ? '+ctrl' : ''}${k.shift ? '+shift' : ''}`; assert.ok(!seen.has(id), id); seen.add(id); }
});
