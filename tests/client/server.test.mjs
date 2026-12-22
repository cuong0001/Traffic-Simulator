// Talks to the real traffic_sandbox program over its real socket.
//   node --test "tests/client/*.test.mjs"
import { test, before, after } from 'node:test';
import assert from 'node:assert/strict';
import net from 'node:net';
import { FLAG } from '../../web_3d/render_3d/stream.js';
import { Page as Client, sleep, start } from './program.mjs';

let program, port;
const Page = { open: () => Client.open(port) };
before(async () => { program = await start(); port = program.port; });
after(() => program?.stop());

test('sends the city, then a steady stream of consistent snapshots', async () => {
  const p = await Page.open();
  const hello = p.last('hello'), world = p.last('world');
  assert.equal(hello.scenarios.length, 7);
  assert.equal(hello.classes.length, 7);
  assert.equal(world.id, 'rush_hour');
  assert.ok(world.edges.length > 8 && world.signals.length === 1);
  for (const e of world.edges) assert.equal(e.pts.length % 4, 0);
  const n = p.shots.length;
  await sleep(1500);
  const got = p.shots.slice(n);
  assert.ok(got.length > 30, `only ${got.length} snapshots in 1.5 s`);
  for (let i = 1; i < got.length; i++) assert.ok(got[i].time > got[i - 1].time);
  const span = got.at(-1).time - got[0].time;
  assert.ok(span > 1.1 && span < 1.9, `simulated ${span} s in 1.5 s`);
  for (const s of got) {
    assert.ok(s.count > 5);
    for (let i = 1; i < s.count; i++) assert.ok(s.id[i] > s.id[i - 1], 'ids must be sorted: playback relies on it');
    assert.ok(s.f.every(Number.isFinite));
    assert.equal(s.overlaps, 0);
  }
  p.close();
});

test('pause, step, speed and reset', async () => {
  const p = await Page.open();
  assert.ok((await p.send('pause', { on: true })).ok);
  await sleep(120);
  const t0 = (await p.fresh('status')).time;
  await sleep(200);
  assert.equal((await p.fresh('status')).time, t0);
  await p.send('step');
  assert.ok(Math.abs((await p.fresh('status')).time - t0 - 1 / 60) < 1e-6);
  await p.send('speed', { x: 4 });
  await p.send('pause', { on: false });
  const a = await p.shot(), at = Date.now();
  await sleep(1000);
  const b = await p.shot();
  const rate = (b.time - a.time) / ((Date.now() - at) / 1000);
  assert.ok(rate > 3 && rate < 5, `4x ran at ${rate}`);
  await p.send('speed', { x: 1 });
  const epoch = b.epoch;
  await p.send('reset');
  assert.equal((await p.shot()).epoch, epoch + 1);
  assert.equal((await p.send('speed', { x: 99 })).ok, false);
  p.close();
});

test('every scenario loads', async () => {
  const p = await Page.open();
  for (const s of p.last('hello').scenarios) {
    assert.ok((await p.send('scenario', { id: s.id })).ok, s.id);
    const world = await p.until(() => p.last('world').id === s.id && p.last('world'));
    const shot = await p.until(() => p.shots.at(-1)?.epoch === world.epoch && p.shots.at(-1));
    assert.ok(shot.count > 0, s.id);
  }
  assert.equal((await p.send('scenario', { id: 'atlantis' })).ok, false);
  await p.send('scenario', { id: 'rush_hour' });
  p.close();
});

test('drop, stall, inspect and remove a vehicle', async () => {
  const p = await Page.open();
  await p.send('clear');
  const edge = p.last('world').edges.find((e) => !e.connector && e.end >= 0);
  const mid = Math.floor(edge.pts.length / 8) * 4;
  const [x, y] = edge.pts.slice(mid, mid + 2);
  assert.equal((await p.send('probe', { cls: 1, x, y })).free, true);
  const { id } = await p.send('drop', { cls: 1, x, y });
  assert.ok(id > 0);
  assert.equal((await p.send('probe', { cls: 1, x, y })).free, false, 'the spot is taken now');
  assert.equal((await p.send('drop', { cls: 1, x, y })).ok, false);
  assert.equal((await p.send('drop', { cls: 1, x: 5000, y: 5000 })).ok, false);
  assert.ok((await p.send('select', { id })).ok);
  assert.equal((await p.fresh('vehicle')).id, id);
  await p.send('stall', { id });
  const s = await p.until(() => { const q = p.shots.at(-1), i = q.id.indexOf(id); return i >= 0 && (q.flags[i] & FLAG.stalled) && q; });
  assert.ok(s.flags[s.id.indexOf(id)] & FLAG.hazard);
  await p.send('remove', { id });
  assert.equal((await p.until(() => p.seen.find((m) => m.t === 'vehicle' && m.gone))).id, id);
  assert.equal((await p.send('stall', { id })).ok, false);
  p.close();
});

test('zones, obstacles, undo and redo', async () => {
  const p = await Page.open();
  await p.send('scenario', { id: 'sandbox' });
  await p.send('clear');
  const edge = p.last('world').edges.find((e) => !e.connector && e.len > 60);
  const { id } = await p.send('zone', { edge: edge.id, s0: 10, s1: 45, d0: -3.4, d1: 3.4 });
  assert.ok(id > 0);
  assert.equal((await p.send('zone', { edge: edge.id, s0: 10, s1: 10.5, d0: 0, d1: 0.2 })).ok, false);
  assert.ok((await p.send('zoneSet', { id, rate: 60, mix: 'motorbikes' })).ok);
  assert.equal((await p.send('zoneSet', { id, mix: [0, 0, 0, 0, 0, 0] })).ok, false);
  assert.equal((await p.send('zoneSet', { id, mix: [1, 2] })).ok, false);
  assert.ok((await p.send('zoneSet', { id, active: false })).ok);
  let items = await p.until(() => p.last('items').zones[0]?.active === false && p.last('items'));
  assert.equal(items.zones[0].rate, 60);
  assert.ok(items.zones[0].mix[0] > 0.9);
  const before = (await p.shot()).count;
  await p.send('zoneBurst', { id, n: 10 });
  await p.until(() => p.shots.at(-1).count >= before + 6);

  const cone = await p.send('obstacle', { kind: 'cone', x: edge.pts[0] + 0, y: edge.pts[1] + 0 });
  assert.ok(cone.ok || cone.error, 'a cone at the very start is either placed or refused with a reason');
  await p.send('undo');
  if (cone.ok) await p.until(() => !p.last('items').obstacles.some((o) => o.id === cone.id));
  p.close();
});

test('signals: next goes through amber, lock holds, times apply', async () => {
  const p = await Page.open();
  await p.send('scenario', { id: 'rush_hour' });
  let st = await p.until(() => { const s = p.last('status'); return s?.signals[0]?.lights.includes('G') && s; });
  assert.ok((await p.send('signal', { id: 0, action: 'next' })).ok);
  await p.until(() => p.last('status').signals[0].lights.includes('Y'));
  assert.equal((await p.send('signal', { id: 0, action: 'lock' })).ok, false, 'an amber cannot be locked');
  // Some lights stay green through another's amber, so ask until the next phase has begun.
  let held = false;
  for (const end = Date.now() + 12000; !held && Date.now() < end; await sleep(50)) held = (await p.send('signal', { id: 0, action: 'lock' })).ok;
  assert.ok(held, 'the next green can be locked');
  st = await p.fresh('status');
  assert.equal(st.signals[0].locked, true);
  assert.ok((await p.send('signal', { id: 0, action: 'times', green: 9, yellow: 4 })).ok);
  st = await p.fresh('status');
  assert.deepEqual(st.signals[0].greens, [9, 9, 9, 9]);
  assert.equal(st.signals[0].yellow, 4);
  assert.equal((await p.send('signal', { id: 7, action: 'next' })).ok, false);
  await p.send('signal', { id: 0, action: 'auto' });
  p.close();
});

test('malformed commands are refused and change nothing', async () => {
  const p = await Page.open();
  const n = p.seen.length;
  const bad = ['', '{', '[]', '1', 'null', '{"c":1}', '{"c":"nope"}', '{"c":"speed"}', '{"c":"speed","x":"fast"}', '{"c":"speed","x":1e999}',
    '{"c":"drop","cls":9,"x":0,"y":0}', '{"c":"drop","cls":-1,"x":0,"y":0}', '{"c":"stall","id":-4}', '{"c":"stall","id":1e30}',
    '{"c":"zone","edge":99999,"s0":0,"s1":9,"d0":0,"d1":2}', '{"c":"set","key":"gravity","value":0}', '{"c":"set","key":"rain","value":3}',
    '{"c":"obstacle","kind":"piano","x":0,"y":0}', '{"c":"signal","id":0,"action":"dance"}', '\u0000\u0001', '{"c":"' + 'x'.repeat(100000) + '"}'];
  for (const b of bad) p.ws.send(b);
  await p.until(() => p.seen.slice(n).filter((m) => m.t === 'reply').length === bad.length);
  for (const m of p.seen.slice(n)) if (m.t === 'reply') assert.equal(m.ok, false);
  assert.ok((await p.shot()).count >= 0, 'still running');
  p.close();
});

// What a raw program can send that a browser never would.
const raw = (text, tail) => new Promise((done) => {
  const s = net.connect(port, '127.0.0.1', () => s.write(text));
  let got = '';
  s.on('data', (d) => { got += d.toString('latin1'); if (tail && got.includes('\r\n\r\n')) { s.write(tail); tail = null; } });
  s.on('close', () => done(got));
  s.on('error', () => done(got));
  setTimeout(() => s.destroy(), 1500);
});
const upgrade = (extra, host = `127.0.0.1:${port}`) =>
  `GET /ws HTTP/1.1\r\nHost: ${host}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n${extra}\r\n`;

test('other web sites cannot connect', async () => {
  const [own, foreign, rebound, plain] = await Promise.all([
    raw(upgrade(`Origin: http://127.0.0.1:${port}\r\n`)), raw(upgrade('Origin: https://evil.example\r\n')),
    raw(upgrade(`Origin: http://evil.example:${port}\r\n`, `evil.example:${port}`)), raw(`GET /ws HTTP/1.1\r\nHost: 127.0.0.1:${port}\r\n\r\n`)]);
  assert.match(own, /^HTTP\/1\.1 101 /);
  assert.match(own, /s3pPLMBiTxaQ9kYGzzhZRbK\+xOo=/, 'the accept key from RFC 6455');
  assert.match(foreign, /^HTTP\/1\.1 403 /);
  assert.match(rebound, /^HTTP\/1\.1 403 /);
  assert.match(plain, /^HTTP\/1\.1 426 /);
});

test('protocol violations end the connection, not the server', async () => {
  const huge = Buffer.from([0x81, 0xff, 0x7f, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 1, 2, 3, 4]);
  await Promise.all([
    raw(upgrade(''), Buffer.from([0x81, 0x02, 0x7b, 0x7d])),          // not masked
    raw(upgrade(''), huge),                                           // says it is 8 EiB long
    raw(upgrade(''), Buffer.from([0x80, 0x80, 0, 0, 0, 0])),          // the tail of nothing
    raw(upgrade(''), Buffer.from([0xf1, 0x80, 0, 0, 0, 0])),          // reserved bits
    raw(upgrade(''), Buffer.from([0x81]))]);                          // half a header
  const p = await Page.open();
  assert.ok((await p.shot()).count >= 0);
  p.close();
});

test('serves the page and nothing outside it', async () => {
  const get = (p) => fetch(`http://127.0.0.1:${port}${p}`);
  const page = await get('/');
  assert.equal(page.status, 200);
  assert.match(page.headers.get('content-type'), /text\/html/);
  assert.match((await get('/render_3d/stream.js')).headers.get('content-type'), /javascript/);
  assert.equal((await get('/nothing.js')).status, 404);
  assert.match(await raw(`GET /../CMakeLists.txt HTTP/1.1\r\nHost: x\r\n\r\n`), /^HTTP\/1\.1 403 /);
  assert.match(await raw(`GET /..\\CMakeLists.txt HTTP/1.1\r\nHost: x\r\n\r\n`), /^HTTP\/1\.1 403 /);
});
