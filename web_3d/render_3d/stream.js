// The binary snapshot stream: decoding, and playing it back smoothly.
// Layout: specs/001-3d-traffic-sandbox/contracts/protocol.md
// No DOM and no three.js in here, so node can test it.

export const MAGIC = 0x33445254;
export const HEADER = 40, STRIDE = 56;
export const FLAG = { brake: 1, left: 2, right: 4, hazard: 8, siren: 16, stalled: 32, crashed: 64, stuck: 128, alert: 256 };
export const STATES = ['Cruising', 'Following', 'Filtering', 'Overtaking', 'Braking', 'Waiting at signal', 'Giving way',
  'Clearing for siren', 'At bus stop', 'Broken down', 'Crashed', 'Stuck'];
// Offsets into the twelve floats of a vehicle.
export const F = { x: 0, y: 1, z: 2, yaw: 3, pitch: 4, roll: 5, v: 6, a: 7, steer: 8, vlat: 9, paint: 10, gap: 11, n: 12 };

export function decodeSnapshot(buffer) {
  if (buffer.byteLength < HEADER) throw new Error('snapshot too short');
  const dv = new DataView(buffer);
  if (dv.getUint32(0, true) !== MAGIC) throw new Error('not a snapshot');
  if (dv.getUint16(4, true) !== 1) throw new Error('unknown snapshot version');
  const count = dv.getUint16(6, true);
  if (buffer.byteLength !== HEADER + count * STRIDE) throw new Error('snapshot length does not match its count');
  const s = {
    time: dv.getFloat64(8, true), epoch: dv.getUint32(16, true), overlaps: dv.getUint32(20, true),
    mean: dv.getFloat32(24, true), flow: dv.getFloat32(28, true), physics: dv.getFloat32(32, true),
    interventions: dv.getUint32(36, true),
    count, id: new Uint32Array(count), cls: new Uint8Array(count), state: new Uint8Array(count),
    flags: new Uint16Array(count), f: new Float32Array(count * F.n),
  };
  const words = new Uint32Array(buffer), floats = new Float32Array(buffer);
  for (let i = 0; i < count; i++) {
    const w = (HEADER + i * STRIDE) >> 2;
    s.id[i] = words[w];
    s.cls[i] = words[w + 1] & 0xff;
    s.state[i] = (words[w + 1] >> 8) & 0xff;
    s.flags[i] = words[w + 1] >>> 16;
    s.f.set(floats.subarray(w + 2, w + 2 + F.n), i * F.n);
  }
  return s;
}

const wrap = (a) => a - 2 * Math.PI * Math.round(a / (2 * Math.PI));

// Plays snapshots back a little behind the newest one, so there is nearly
// always one on either side of the moment being drawn.
export class Playback {
  constructor(delay = 0.075) {
    this.delay = delay;   // seconds of real time
    this.shots = [];
    this.time = 0;        // simulated time being shown
    this.rate = 1;        // simulated seconds per real second
    this.paused = false;
    this.arrived = 0;
    this.now = 0;
    this.out = { count: 0, id: [], cls: [], state: [], flags: [], f: new Float32Array(0) };
  }

  push(shot, now) {
    const last = this.shots[this.shots.length - 1];
    if (last && (last.epoch !== shot.epoch || shot.time < last.time)) this.shots.length = 0;
    if (!this.shots.length) this.time = shot.time;
    // The same instant again: something was edited while paused.
    else if (shot.time === last.time) this.shots.length--;
    this.shots.push(shot);
    if (this.shots.length > 12) this.shots.shift();
    this.arrived = now;
  }

  get latest() { return this.shots[this.shots.length - 1]; }

  // Moves on by `dt` real seconds and returns the interpolated vehicles.
  advance(now, dt) {
    const { shots, out } = this;
    if (!shots.length) { out.count = 0; return out; }
    const newest = shots[shots.length - 1].time;
    if (this.paused) {
      this.time = newest;
    } else {
      const want = newest + (Math.min(0.2, now - this.arrived) - this.delay) * this.rate;
      const error = want - this.time;
      if (Math.abs(error) > 0.4 * Math.max(1, this.rate)) this.time = want;
      else this.time += dt * this.rate + error * Math.min(1, dt * 4);
      this.time = Math.min(newest, Math.max(shots[0].time, this.time));
    }
    let b = shots.length - 1;
    while (b > 0 && shots[b - 1].time >= this.time) b--;
    this.blend(shots[Math.max(0, b - 1)], shots[b]);
    return out;
  }

  blend(a, b) {
    const { out } = this;
    const span = b.time - a.time;
    const k = span > 0 ? Math.min(1, Math.max(0, (this.time - a.time) / span)) : 1;
    if (out.f.length < b.count * F.n) out.f = new Float32Array((b.count + 64) * F.n);
    let n = 0, i = 0;
    // Both lists are in order of id: vehicles are appended and never reordered.
    for (let j = 0; j < b.count; j++) {
      const id = b.id[j];
      while (i < a.count && a.id[i] < id) i++;
      const known = i < a.count && a.id[i] === id;
      if (!known && k < 0.5) continue;
      const p = j * F.n, q = i * F.n, o = n * F.n;
      for (let c = 0; c < F.n; c++) out.f[o + c] = known ? a.f[q + c] + (b.f[p + c] - a.f[q + c]) * k : b.f[p + c];
      if (known) out.f[o + F.yaw] = a.f[q + F.yaw] + wrap(b.f[p + F.yaw] - a.f[q + F.yaw]) * k;
      out.id[n] = id;
      out.cls[n] = b.cls[j];
      out.state[n] = b.state[j];
      out.flags[n] = b.flags[j];
      n++;
    }
    out.count = n;
  }

  // Index of a vehicle in the last blended frame, or -1. The ids are sorted.
  find(id) {
    let lo = 0, hi = this.out.count - 1;
    while (lo <= hi) {
      const m = (lo + hi) >> 1, v = this.out.id[m];
      if (v === id) return m;
      if (v < id) lo = m + 1; else hi = m - 1;
    }
    return -1;
  }
}

// The connection. Comes back by itself when the server restarts.
export class Connection {
  constructor(url, handlers) {
    this.url = url;
    this.on = handlers;      // {snapshot, message, open, lost}
    this.rid = 1;
    this.waiting = new Map();
    this.open();
  }

  open() {
    const ws = this.ws = new WebSocket(this.url);
    ws.binaryType = 'arraybuffer';
    ws.onopen = () => this.on.open?.();
    ws.onmessage = (e) => {
      if (typeof e.data !== 'string') { this.on.snapshot(decodeSnapshot(e.data)); return; }
      const m = JSON.parse(e.data);
      if (m.t === 'reply') { this.waiting.get(m.rid)?.(m); this.waiting.delete(m.rid); }
      this.on.message(m);
    };
    ws.onclose = () => {
      for (const done of this.waiting.values()) done({ ok: false, error: 'connection lost' });
      this.waiting.clear();
      this.on.lost?.();
      setTimeout(() => this.open(), 1000);
    };
  }

  // Resolves to the reply; a refusal is a normal answer, not an exception.
  send(c, fields = {}) {
    if (this.ws.readyState !== 1) return Promise.resolve({ ok: false, error: 'not connected' });
    const rid = this.rid++;
    this.ws.send(JSON.stringify({ c, rid, ...fields }));
    return new Promise((done) => this.waiting.set(rid, done));
  }
}
