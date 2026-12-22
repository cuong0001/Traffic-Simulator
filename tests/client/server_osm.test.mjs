// Real places, road surgery, magnets and rescues over the real socket.
import { test, before, after } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import path from 'node:path';
import { root, sleep, start } from './program.mjs';

let program;
before(async () => { program = await start('--scenario', 'osm_berlin'); });
after(() => program?.stop());

const spec = (id) => JSON.parse(readFileSync(path.join(root, 'data/osm', id + '.json'), 'utf8'));
const street = (world, f) => world.edges.find((e) => !e.connector && f(e));
const at = (e, k) => { const i = Math.round((e.pts.length / 4 - 1) * k) * 4; return { x: e.pts[i], y: e.pts[i + 1], yaw: e.pts[i + 3] }; };
const flow = (p, id) => p.last('roads').state.find((s) => s[0] === id)?.[1];  // 0 open, 1 running empty, 2 shut

test('offers the bundled places and opens one with its buildings', async () => {
  const p = await program.open();
  const { places } = p.last('hello'), w = p.last('world');
  assert.deepEqual(places.map((q) => q.id), ['osm_hcmc', 'osm_shibuya', 'osm_berlin']);
  assert.equal(w.id, 'osm_berlin');
  assert.equal(w.mirror, false);
  assert.ok(w.place.buildings.length > 100 && w.place.radius === 350 && /OpenStreetMap/.test(w.place.credit));
  assert.ok(p.last('roads').state.length > 20);
  assert.ok((await p.shot()).count > 20, 'traffic is running already');
  p.close();
});

test('shows Tokyo driving on the left, on a map that is not mirrored', async () => {
  const p = await program.open();
  const r = await p.send('map', { spec: spec('shibuya') });
  assert.ok(r.ok, r.error);
  const w = p.last('world'), s = spec('shibuya');
  assert.equal(w.mirror, true);
  // Every carriageway lies on a mapped road, and of a two-way road the ribbon in use is on its left.
  let left = 0, right = 0;
  for (const e of w.edges) {
    if (e.connector || e.twin < 0) continue;
    const a = at(e, 0.5), t = at(w.edges[e.twin], 0.5), nx = Math.sin(a.yaw), ny = -Math.cos(a.yaw);  // to the right of travel
    if ((t.x - a.x) * nx + (t.y - a.y) * ny > 0) ++left; else ++right;
  }
  assert.ok(left > 30 && right === 0, `${left} keep left, ${right} keep right`);
  const near = (x, y) => {
    let best = 1e9;
    for (const q of s.ways) for (let i = 0; i + 3 < q.pts.length; i += 2) {
      const [ax, ay, bx, by] = q.pts.slice(i, i + 4), dx = bx - ax, dy = by - ay, k = Math.max(0, Math.min(1, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy || 1)));
      best = Math.min(best, Math.hypot(x - ax - k * dx, y - ay - k * dy));
    }
    return best;
  };
  const off = w.edges.filter((e) => !e.connector).map((e) => at(e, 0.5)).map((q) => near(q.x, q.y));
  assert.ok(Math.max(...off) < 16, `furthest from a mapped road: ${Math.max(...off).toFixed(1)} m`);
  // A drop lands where it was asked for, seen from the page.
  const e = street(w, (q) => q.len > 100), q = at(e, 0.5);
  const probe = await p.send('probe', { cls: 1, x: q.x, y: q.y });
  assert.ok(probe.ok && Math.hypot(probe.x - q.x, probe.y - q.y) < 0.1 && Math.abs(probe.yaw - q.yaw) < 0.05);
  p.close();
});

test('turns a street round, closes a lane, and takes both back', async () => {
  const p = await program.open();
  await p.send('scenario', { id: 'osm_berlin' });
  const w = p.last('world');
  // A street whose direction can be changed: ask, as the page does.
  let turned = null;
  for (const e of w.edges.filter((q) => !q.connector && !q.ring && q.len < 200 && q.twin < 0)) if (!turned && (await p.send('road', { edge: e.id, flow: 'against' })).ok) turned = e;
  assert.ok(turned);
  await p.send('speed', { x: 8 });
  const back = await p.until(() => p.last('roads').edges.find((e) => e.reverses === turned.id));
  await p.until(() => flow(p, turned.id) === 2 && flow(p, back.id) === 0, 30000);
  assert.ok(Math.abs(at(back, 0).x - at(turned, 1).x) < 0.01, 'the same asphalt, the other way');

  const wide = street(w, (e) => e.lanes === 3 && e.len > 100 && e.id !== turned.id);
  assert.ok((await p.send('lane', { edge: wide.id, lane: wide.lanes - 1, open: false })).ok);
  await p.until(() => p.last('items').obstacles.filter((o) => o.work >= 0 && o.kind === 'cone').length > 5);
  assert.ok(p.last('roads').limits[wide.id], 'the page learns how much is left of the road');
  const middle = await p.send('lane', { edge: wide.id, lane: wide.lanes - 2, open: false });
  assert.ok(middle.ok, 'the lane beside it is next');
  assert.equal((await p.send('lane', { edge: wide.id, lane: 0, open: false })).ok, false, 'one lane stays open');
  const cone = p.last('items').obstacles.find((o) => o.work >= 0);
  assert.match((await p.send('removeObstacle', { id: cone.id })).error, /closed lane/);

  for (let k = 0; k < 3; ++k) assert.ok((await p.send('undo')).ok);
  await p.until(() => !p.last('items').obstacles.length && flow(p, turned.id) === 0, 30000);
  assert.equal(p.last('roads').streets.length, 0);
  assert.equal((await p.send('undo')).ok, false);
  p.close();
});

test('switches lights, forbids a turn, changes a limit', async () => {
  const p = await program.open();
  await p.send('scenario', { id: 'osm_hcmc' });
  const w = p.last('world'), dark = w.junctions.find((j) => j.signal >= 0);
  assert.ok((await p.send('junction', { id: dark.id, lights: false })).ok);
  assert.equal((await p.until(() => p.last('roads').junctions[dark.id].signal === -1 && p.last('roads'))).signals[dark.signal].on, false);
  assert.match((await p.send('signal', { id: dark.signal, action: 'next' })).error, /switched off/);
  assert.ok((await p.send('undo')).ok);
  await p.until(() => p.last('roads').junctions[dark.id].signal >= 0);
  let banned = 0;
  for (const c of w.edges.filter((e) => e.connector)) if (!banned && (await p.send('junction', { id: c.junction, ban: c.id, on: true })).ok) banned = c.id;
  await p.until(() => p.last('roads').bans.includes(banned));
  const e = street(w, (q) => q.len > 60);
  assert.ok((await p.send('road', { edge: e.id, speed: 30 })).ok);
  await p.until(() => p.last('roads').state.find((s) => s[0] === e.id)[2] === 30);
  assert.equal((await p.send('road', { edge: e.id, speed: 300 })).ok, false);
  p.close();
});

test('saves a changed place and opens it again as it was', async () => {
  const p = await program.open();
  await p.send('map', { spec: spec('shibuya') });
  const w = p.last('world');
  const wide = street(w, (e) => e.lanes >= 2 && e.len > 90 && !e.ring);
  assert.ok((await p.send('lane', { edge: wide.id, lane: wide.lanes - 1, open: false })).ok);
  const main = street(w, (e) => e.len > 80 && e.start >= 0 && e.end >= 0 && e.id !== wide.id);
  assert.ok((await p.send('magnet', { edge: main.id, s0: 20, s1: 50, kind: 'mall', label: 'Market' })).ok);
  const z = await p.send('zone', { edge: main.id, s0: 5, s1: 30, d0: -1.5, d1: 1.5 });
  assert.ok(z.ok, z.error);
  const q = at(main, 0.8);
  assert.ok((await p.send('obstacle', { kind: 'cone', x: q.x, y: q.y })).ok);
  await p.send('junction', { id: w.junctions.find((j) => j.signal >= 0).id, lights: false });
  const { file } = await p.send('save');
  assert.ok(file.ways.length && file.buildings.length && file.streets.length > 100 && file.bounds.north > file.bounds.south);
  assert.equal(file.edits.magnets[0].label, 'Market');

  const before = p.last('items');
  await p.send('scenario', { id: 'rush_hour' });
  const r = await p.send('map', { spec: file });
  assert.ok(r.ok, r.error);
  assert.equal(r.skipped, 0);
  await p.until(() => p.last('items').magnets.length === 1);
  const now = p.last('items');
  assert.equal(now.magnets[0].label, 'Market');
  assert.ok(Math.abs(now.magnets[0].s0 - before.magnets[0].s0) < 0.5);
  assert.equal(now.zones.length, 1);
  assert.equal(now.obstacles.filter((o) => o.user).length, 1);
  assert.equal(p.last('roads').streets.length, 1);
  assert.equal(p.last('roads').junctions.filter((j) => j.signal >= 0).length, w.junctions.filter((j) => j.signal >= 0).length - 1);
  assert.equal(now.undo, 0, 'opening a file is not something to undo');
  p.close();
});

test('counts visitors of a magnet and follows a rescue to its end', async () => {
  const p = await program.open();
  await p.send('scenario', { id: 'osm_berlin' });
  await p.send('speed', { x: 8 });
  const w = p.last('world'), main = street(w, (e) => e.len > 90 && e.lanes >= 3 && !e.ring);
  const m = await p.send('magnet', { edge: main.id, s0: 20, s1: 60, kind: 'stadium' });
  assert.ok(m.ok, m.error);
  assert.ok((await p.send('magnetSet', { id: m.id, pull: 0.9, pause: 2, label: 'Arena' })).ok);
  const to = at(street(w, (e) => e.ring), 0.5);
  const d = await p.send('dispatch', { kind: 'ambulance', tx: to.x, ty: to.y });
  assert.ok(d.ok, d.error);
  const first = (await p.until(() => p.last('status').missions[0] && p.last('status'))).missions[0];
  assert.ok(first.id === d.id && first.phase === 'driving' && first.path.length > 1 && first.total > 50);
  const end = await p.until(() => p.last('status').missions.find((q) => q.phase === 'arrived'), 40000);
  assert.ok(end.elapsed > 5 && end.distance === 0);
  await p.until(() => p.last('status').magnets[0].arrivals > 0, 40000);
  const { kpi } = p.last('status');
  assert.ok(kpi.speed > 0 && kpi.flow > 0 && kpi.congested >= 0 && kpi.span > 20);
  p.close();
});

test('intensity and regional mix', async () => {
  const p = await program.open();
  await p.send('set', { key: 'intensity', value: 100 });
  assert.ok((await p.send('set', { key: 'region', value: 'freight' })).ok);
  const s = (await p.fresh('status')).settings;
  assert.equal(s.intensity, 100);
  assert.equal(s.region, 'freight');
  assert.ok(s.demand > 2);
  assert.equal((await p.send('set', { key: 'region', value: 'martian' })).ok, false);
  await p.send('set', { key: 'intensity', value: 50 });
  p.close();
});

test('refuses what is not a map, and stays where it is', async () => {
  const p = await program.open(), before = p.last('world').epoch;
  for (const bad of [{}, { format: 'traffic-sandbox-map', version: 1 }, { format: 'traffic-sandbox-map', version: 9, ways: [] },
    { format: 'traffic-sandbox-map', version: 1, radius: 350, ways: [{ kind: 'primary', nodes: [1, 2], pts: [0, 0, 1e9, 5] }] },
    { format: 'traffic-sandbox-map', version: 1, base: 'nowhere' }, { ...spec('berlin'), edits: { roads: [{ at: 'x' }], zones: [{}], magnets: 7, junctions: [null] } }]) {
    const r = await p.send('map', { spec: bad });
    if (!bad.edits) { assert.equal(r.ok, false); assert.ok(r.error.length > 10); }
  }
  await sleep(100);
  assert.ok(p.last('world').epoch <= before + 1);
  p.close();
});
