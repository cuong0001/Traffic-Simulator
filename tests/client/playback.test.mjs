// Reading the binary stream and playing it back smoothly. No browser needed.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { F, FLAG, HEADER, MAGIC, Playback, STRIDE, decodeSnapshot } from '../../web_3d/render_3d/stream.js';

// A snapshot as the server writes it. cars: {id, cls, state, flags, x, y, yaw, v}
function pack(time, cars, { epoch = 1, version = 1, magic = MAGIC, count = cars.length } = {}) {
  const b = new ArrayBuffer(HEADER + cars.length * STRIDE), d = new DataView(b);
  d.setUint32(0, magic, true); d.setUint16(4, version, true); d.setUint16(6, count, true);
  d.setFloat64(8, time, true); d.setUint32(16, epoch, true);
  cars.forEach((c, i) => {
    const o = HEADER + i * STRIDE;
    d.setUint32(o, c.id, true); d.setUint8(o + 4, c.cls ?? 1); d.setUint8(o + 5, c.state ?? 0); d.setUint16(o + 6, c.flags ?? 0, true);
    for (const [k, v] of Object.entries({ x: c.x ?? 0, y: c.y ?? 0, yaw: c.yaw ?? 0, v: c.v ?? 0 })) d.setFloat32(o + 8 + F[k] * 4, v, true);
  });
  return b;
}
const shot = (...a) => decodeSnapshot(pack(...a));
const car = (p, id) => { const i = p.find(id); return i < 0 ? null : { x: p.out.f[i * F.n + F.x], yaw: p.out.f[i * F.n + F.yaw], cls: p.out.cls[i], flags: p.out.flags[i] }; };

test('reads what the server wrote', () => {
  const s = shot(12.5, [{ id: 7, cls: 5, state: 3, flags: FLAG.siren | FLAG.left, x: 3.5, y: -2, yaw: 1, v: 9 }, { id: 9, cls: 0 }]);
  assert.deepEqual([s.time, s.count, [...s.id], [...s.cls], s.state[0]], [12.5, 2, [7, 9], [5, 0], 3]);
  assert.equal(s.flags[0], FLAG.siren | FLAG.left);
  assert.deepEqual([s.f[F.x], s.f[F.y], s.f[F.yaw], s.f[F.v]], [3.5, -2, 1, 9]);
});

test('refuses anything else', () => {
  assert.throws(() => decodeSnapshot(new ArrayBuffer(8)), /too short/);
  assert.throws(() => shot(0, [], { magic: 1 }), /not a snapshot/);
  assert.throws(() => shot(0, [], { version: 2 }), /version/);
  assert.throws(() => shot(0, [{ id: 1 }], { count: 2 }), /length/);
});

test('a car at constant speed moves evenly, whatever the arrival times', () => {
  const p = new Playback(), v = 12, late = [0, 0.004, -0.006, 0.009, 0.002, -0.008];
  let sent = 0, clock = 0, last = null, worst = 0;
  while (clock < 3) {
    while (sent / 30 + late[sent % 6] <= clock) { p.push(shot(sent / 30, [{ id: 1, x: v * sent / 30 }]), clock); sent++; }
    p.advance(clock, 1 / 60);
    const c = car(p, 1);
    if (clock > 0.5) worst = Math.max(worst, Math.abs(c.x - last - v / 60));
    last = c?.x ?? last;
    clock += 1 / 60;
  }
  assert.ok(worst < 0.03, `a step was off by ${worst.toFixed(3)} m`);
  const behind = sent / 30 - p.time;
  assert.ok(behind > 0.03 && behind < 0.16, `shown ${behind.toFixed(3)} s behind`);
});

test('turning past 180 degrees goes the short way', () => {
  const p = new Playback();
  p.push(shot(0, [{ id: 1, yaw: 3.1 }]), 0); p.push(shot(1, [{ id: 1, yaw: -3.1 }]), 0);
  p.time = 0.5; p.blend(p.shots[0], p.shots[1]);
  assert.ok(Math.abs(Math.abs(car(p, 1).yaw) - Math.PI) < 1e-5);
});

test('vehicles come and go without mixing with their neighbours', () => {
  const p = new Playback(), a = shot(0, [{ id: 1, x: 0 }, { id: 2, x: 100 }, { id: 5, x: 200 }]), b = shot(1, [{ id: 2, x: 110 }, { id: 5, x: 210 }, { id: 8, cls: 4, x: 300 }]);
  p.push(a, 0); p.push(b, 0);
  p.time = 0.25; p.blend(a, b);
  assert.deepEqual([car(p, 1), car(p, 2).x, car(p, 5).x, car(p, 8)], [null, 102.5, 202.5, null]);
  p.time = 0.75; p.blend(a, b);
  assert.equal(car(p, 8).x, 300);
  assert.equal(car(p, 8).cls, 4);
});

test('pausing shows the newest state, edits included', () => {
  const p = new Playback();
  p.push(shot(5, [{ id: 1, x: 0 }]), 0); p.push(shot(5.1, [{ id: 1, x: 1 }]), 0.1);
  p.paused = true;
  p.push(shot(5.1, [{ id: 1, x: 1 }, { id: 2, x: 7 }]), 0.2);
  p.advance(0.2, 0.016);
  assert.equal(p.out.count, 2);
  assert.equal(p.shots.length, 2);
  assert.equal(car(p, 2).x, 7);
});

test('a new scenario forgets the old one', () => {
  const p = new Playback();
  p.push(shot(100, [{ id: 1 }]), 0); p.push(shot(101, [{ id: 1 }]), 0.1);
  p.push(shot(40, [{ id: 3, x: 9 }], { epoch: 2 }), 0.2);
  p.advance(0.2, 0.016);
  assert.equal(p.time, 40);
  assert.deepEqual([car(p, 1), car(p, 3).x], [null, 9]);
});
