// The parts of the browser that turn a place on Earth into a map, against
// numbers that can be worked out by hand. No browser and no internet needed.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { EARTH, Local, TILE, latOfTile, lonOfTile, mosaic, tileX, tileY } from '../../web_3d/osm/geo.js';
import { MIRRORS, MapError, download } from '../../web_3d/osm/overpass.js';
import { FORMAT, VERSION, overpassQuery, speedOf, toSpec, whyNotSpec } from '../../web_3d/osm/spec.js';
import { keyOf, recall, remember } from '../../web_3d/osm/store.js';
import { MARGIN, SOURCES, stitch, strips } from '../../web_3d/render_3d/satellite.js';
import { area, buildingGeometry, fit, guessHeight, inside } from '../../web_3d/render_3d/osmcity.js';
import { Ribbon } from '../../web_3d/render_3d/roadmap.js';
import { clampRadius, nameFor, parsePoint, readout } from '../../web_3d/player_ux/mappicker.js';
import { KPIS, change, readings } from '../../web_3d/player_ux/baseline.js';
import { MiniMap } from '../../web_3d/player_ux/minimap.js';
import { openLanes } from '../../web_3d/player_ux/roadcard.js';
import { TOOLS } from '../../web_3d/player_ux/tools.js';
import { KEYS } from '../../web_3d/player_ux/input.js';

const near = (a, b, tol, what) => assert.ok(Math.abs(a - b) <= tol, `${what ?? ''} ${a} should be ${b} +- ${tol}`);
const PLACES = [[10.78261, 106.69593], [35.6595, 139.7005], [52.5127, 13.3205], [-33.8587, 151.214], [64.1466, -21.9426], [0, 0], [-17.8, 179.999]];

// ---- one projection for everything

test('metres and degrees convert both ways', () => {
  for (const [lat, lon] of PLACES) {
    const p = new Local(lat, lon);
    near(p.x(lon), 0, 1e-9); near(p.y(lat), 0, 1e-9);
    near(p.y(lat + 0.001), EARTH * 0.001 * Math.PI / 180, 1e-6, 'a thousandth of a degree north');
    near(p.x(lon + 0.001), EARTH * 0.001 * Math.PI / 180 * Math.cos(lat * Math.PI / 180), 1e-6, 'and east');
    near(p.x(p.lonAt(417.5)), 417.5, 1e-6); near(p.y(p.latAt(-380.25)), -380.25, 1e-6);
  }
  near(new Local(0, 179.999).x(-179.999), EARTH * 0.002 * Math.PI / 180, 1e-6, 'across the date line');
});

test('tiles know where they are', () => {
  near(tileX(-180, 3), 0, 1e-9); near(tileX(180, 3), 8, 1e-9); near(tileY(0, 3), 4, 1e-9);
  near(tileY(85.0511287798066, 3), 0, 1e-6, 'the top edge of the map');
  for (const [lat, lon] of PLACES) { near(latOfTile(tileY(lat, 17), 17), lat, 1e-9); near(lonOfTile(tileX(lon, 17), 17), lon, 1e-9); }
});

test('no place needs more than 36 tiles, and the finest zoom that fits is used', () => {
  for (const [lat, lon] of PLACES.slice(0, 6)) for (const radius of [150, 350, 600]) {
    const p = new Local(lat, lon), half = radius + MARGIN, m = mosaic(p, half);
    assert.ok(m.nx <= 6 && m.ny <= 6 && m.nx * m.ny <= 36, `${m.nx} x ${m.ny}`);
    assert.ok(tileX(p.lonAt(-half), m.z) >= m.x0 && tileX(p.lonAt(half), m.z) <= m.x0 + m.nx, 'covers it from west to east');
    assert.ok(tileY(p.latAt(half), m.z) >= m.y0 && tileY(p.latAt(-half), m.z) <= m.y0 + m.ny, 'and from north to south');
    if (m.z < 18) { const z = m.z + 1; assert.ok(Math.floor(tileX(p.lonAt(half), z)) - Math.floor(tileX(p.lonAt(-half), z)) >= 6 || Math.floor(tileY(p.latAt(-half), z)) - Math.floor(tileY(p.latAt(half), z)) >= 6, 'one step closer would be too many'); }
  }
});

test('the photo lies on the roads to within a metre, everywhere', () => {
  for (const [lat, lon] of PLACES.slice(0, 6)) for (const radius of [150, 350, 600]) {
    const place = { lat, lon, radius }, p = new Local(lat, lon), half = radius + MARGIN, size = 2048, m = mosaic(p, half), rows = strips(place, size, m);
    assert.equal(rows.reduce((n, s) => n + s.h, 0), size, 'the strips fill the picture');
    let worst = 0;
    for (let x = -radius; x <= radius; x += radius / 5) for (let y = -radius; y <= radius; y += radius / 23) {
      // Where the ground shader reads the point (x, y), and which spot on Earth is drawn there.
      const u = (x + half) / (2 * half) * size, v = (half - y) / (2 * half) * size, s = rows.find((r) => v >= r.v && v <= r.v + r.h);
      const at = [m.x0 + (s.sx + s.sw * u / size) / TILE, m.y0 + (s.sy + s.sh * (v - s.v) / s.h) / TILE];
      worst = Math.max(worst, Math.hypot(p.x(lonOfTile(at[0], m.z)) - x, p.y(latOfTile(at[1], m.z)) - y));
    }
    assert.ok(worst < 1, `${worst.toFixed(3)} m at ${lat}, ${lon} with radius ${radius}`);
    assert.ok(worst < 0.05, `in fact far better: ${worst}`);
  }
});

const painter = () => { const log = []; return { log, canvas: (width, height) => ({ width, height, getContext: () => ({ drawImage: (...a) => log.push(a) }) }) }; };

test('the photo falls back: a coarser zoom, then another source, then none', async () => {
  const place = { lat: 10.78, lon: 106.69, radius: 350 }, host = (u) => new URL(u).host, asked = [];
  const run = (load, more = {}) => stitch(place, { load: async (u) => { asked.push(u); return load(u); }, canvas: painter().canvas, ...more });
  let counts = [];
  const good = await run(async () => ({}), { onTile: (n, all) => counts.push([n, all]) });
  assert.equal(good.source, SOURCES[0]);
  assert.equal(good.half, 395);
  assert.equal(good.canvas.width, 2048);
  assert.deepEqual(counts.at(-1), [asked.length, asked.length], 'every tile is reported');
  const { zoom } = good, zoomOf = (u) => +/tile\/(\d+)\//.exec(u)[1];

  const coarser = await run(async (u) => { if (host(u).includes('arcgis') && zoomOf(u) === zoom && u.includes('/' + Math.floor(tileX(place.lon, zoom)))) throw new Error('404'); return {}; });
  assert.equal(coarser.source, SOURCES[0]);
  assert.equal(coarser.zoom, zoom - 1, 'a tile that does not exist means one step back');

  const other = await run(async (u) => { if (host(u).includes('arcgis')) throw new Error('down'); return {}; });
  assert.equal(other.source, SOURCES[1], 'then the street map');
  assert.equal(await run(async () => { throw new Error('offline'); }), null, 'and the drawn ground if there is nothing');

  const stop = new AbortController();
  const p = run(() => new Promise((ok) => setTimeout(() => ok({}), 20)), { signal: stop.signal });
  stop.abort();
  await assert.rejects(p, { name: 'AbortError' });
});

// ---- map servers

const reply = (body, status = 200) => ({ ok: status < 400, status, text: async () => (typeof body === 'string' ? body : JSON.stringify(body)) });
const ROADS = { elements: [{ type: 'way', id: 1, nodes: [1, 2], tags: { highway: 'residential' } }] };
const HERE = { lat: 10.78, lon: 106.69, radius: 350 };

test('a busy, broken or silent map server is passed over', async () => {
  const steps = [], asked = [];
  const answers = [() => reply('slow down', 429), () => reply('<html>error</html>'), () => reply({ remark: 'runtime error: Query timed out' }), () => reply(ROADS)];
  const got = await download(HERE, { onStep: (s) => steps.push(s), fetcher: async (url, o) => { asked.push(url); assert.match(decodeURIComponent(o.body), /around:390,10\.780000,106\.690000/); return answers[asked.length - 1](); } });
  assert.deepEqual(got, ROADS);
  assert.deepEqual(asked, MIRRORS);
  assert.match(steps[1], /is limiting requests\. Trying/);
  assert.match(steps[2], /is out of order/);
  assert.match(steps[3], /ran out of time/);
});

test('when none answers, the message says which and what to do', async () => {
  const silent = (url, { signal }) => new Promise((_, no) => signal.addEventListener('abort', () => no(new DOMException('x', 'AbortError'))));
  await assert.rejects(download(HERE, { mirrors: MIRRORS.slice(0, 2), wait: 20, fetcher: silent }), (e) => e instanceof MapError && /did not answer in time.*did not answer in time.*Wait a minute.*ready-made/s.test(e.message));
  await assert.rejects(download(HERE, { fetcher: async () => { throw new TypeError('no network'); } }), /cannot be reached/);
  let n = 0;
  await assert.rejects(download(HERE, { fetcher: async () => { ++n; return reply({ elements: [] }); } }), /no roads for cars/);
  assert.equal(n, 1, 'an empty place is empty on every server');
});

test('a download can be called off', async () => {
  const stop = new AbortController(); let n = 0;
  const p = download(HERE, { signal: stop.signal, fetcher: (url, { signal }) => { ++n; return new Promise((_, no) => signal.addEventListener('abort', () => no(new DOMException('x', 'AbortError')))); } });
  setTimeout(() => stop.abort(), 10);
  await assert.rejects(p, { name: 'AbortError' });
  assert.equal(n, 1, 'no other server is asked afterwards');
});

test('asks only for roads that cars may use', () => {
  const q = overpassQuery(10.78, 106.69, 350);
  for (const kind of ['motorway', 'residential', 'living_street', 'tertiary_link']) assert.ok(q.includes(kind), kind);
  for (const kind of ['footway', 'cycleway', 'steps', 'path']) assert.ok(!q.includes(kind), kind);
  assert.match(q, /\[timeout:\d+\]/);
});

// ---- the map format

const node = (id, x, y, tags) => { const p = new Local(HERE.lat, HERE.lon); return { type: 'node', id, lat: p.latAt(y), lon: p.lonAt(x), ...(tags && { tags }) }; };
const outline = (...xy) => { const p = new Local(HERE.lat, HERE.lon), g = []; for (let i = 0; i < xy.length; i += 2) g.push({ lat: p.latAt(xy[i + 1]), lon: p.lonAt(xy[i]) }); return g; };

test('reads streets, their tags and their controls', () => {
  const s = toSpec({ elements: [
    node(1, 0, 0, { highway: 'traffic_signals' }), node(2, 100, 0), node(3, 200, 50, { highway: 'crossing' }), node(4, 40, 9, { highway: 'bus_stop', name: 'Chợ' }), node(5, 60, 60, { highway: 'traffic_signals' }),
    { type: 'way', id: 11, nodes: [1, 2, 3], tags: { highway: 'primary', name: 'Lê Lợi', lanes: '4', 'lanes:forward': '3', 'lanes:backward': '1', maxspeed: '50', width: '14 m' } },
    { type: 'way', id: 12, nodes: [1, 2], tags: { highway: 'secondary_link', oneway: '-1', maxspeed: '30 mph', bridge: 'yes' } },
    { type: 'way', id: 13, nodes: [1, 2, 3, 1], tags: { highway: 'tertiary', junction: 'roundabout', tunnel: 'yes' } },
    { type: 'way', id: 14, nodes: [1, 3], tags: { highway: 'residential', access: 'private' } },
    { type: 'way', id: 15, nodes: [1, 3], tags: { highway: 'footway' } },
    { type: 'way', id: 16, nodes: [1, 99], tags: { highway: 'residential' } },
  ] }, HERE);
  assert.deepEqual(s.ways.map((w) => w.id), [11, 12, 13], 'private ways, footpaths and stumps are left out');
  assert.deepEqual(s.ways[0], { id: 11, kind: 'primary', nodes: [1, 2, 3], pts: [0, 0, 100, 0, 200, 50], name: 'Lê Lợi', lanes: 4, fwd: 3, bwd: 1, speed: 50, width: 14 });
  assert.deepEqual(s.ways[1], { id: 12, kind: 'secondary', nodes: [2, 1], pts: [100, 0, 0, 0], link: true, oneway: true, speed: 48, level: 1 }, 'drawn against its direction, so turned round');
  assert.equal(s.ways[2].roundabout && s.ways[2].oneway, true); assert.equal(s.ways[2].level, -1);
  assert.deepEqual(s.controls.map((c) => [c.kind, c.node]), [['signals', 1], ['crossing', 3], ['bus_stop', 4]], 'lights that are on no road are left out');
  assert.equal(s.format, FORMAT); assert.equal(s.version, VERSION); assert.equal(s.credit, '© OpenStreetMap contributors');
  assert.equal(s.drive, 'right');
});

test('knows on which side people drive', () => {
  const side = (tags) => toSpec({ elements: [{ type: 'area', id: 1, tags }] }, HERE).drive;
  assert.equal(side({ 'ISO3166-1': 'JP' }), 'left'); assert.equal(side({ 'ISO3166-1': 'GB' }), 'left');
  assert.equal(side({ 'ISO3166-1': 'VN' }), 'right'); assert.equal(side({ 'ISO3166-1': 'XX', driving_side: 'left' }), 'left');
});

test('reads buildings with their height, parks and water', () => {
  const box = outline(0, 0, 20, 0, 20, 10, 0, 10, 0, 0);
  const s = toSpec({ elements: [
    { type: 'way', id: 1, geometry: box, tags: { building: 'yes', height: '24.5' } },
    { type: 'way', id: 2, geometry: box, tags: { building: 'yes', 'building:levels': '5' } },
    { type: 'way', id: 3, geometry: box, tags: { building: 'yes' } },
    { type: 'way', id: 4, geometry: box, tags: { building: 'roof' } },
    { type: 'way', id: 5, geometry: box, tags: { leisure: 'park' } },
    { type: 'relation', id: 6, tags: { natural: 'water', type: 'multipolygon' }, members: [{ role: 'outer', geometry: outline(0, 0, 50, 0, 50, 50) }, { role: 'outer', geometry: outline(0, 0, 0, 50, 50, 50) }, { role: 'inner', geometry: outline(10, 10, 20, 10, 20, 20, 10, 10) }] },
  ] }, HERE);
  assert.deepEqual(s.buildings.map((b) => b.h), [24.5, 16, undefined]);
  assert.deepEqual(s.buildings[0].pts, [0, 0, 20, 0, 20, 10, 0, 10], 'metres, closed implicitly');
  assert.deepEqual(s.areas.map((a) => a.kind), ['park', 'water']);
  assert.equal(Math.abs(area(s.areas[1].pts.reduce((l, v, i, p) => (i % 2 ? l : [...l, [v, p[i + 1]]]), []))), 2500, 'the two halves of the lake are joined');
});

test('speed limits in every spelling', () => {
  assert.deepEqual(['50', '30 mph', 'walk', 'VN:urban', 'DE:rural', 'none', '', undefined].map(speedOf), [50, 48, 10, 50, 90, 0, 0, 0]);
});

test('tells our own files from others', () => {
  const s = toSpec({ elements: [node(1, 0, 0), node(2, 50, 0), { type: 'way', id: 1, nodes: [1, 2], tags: { highway: 'residential' } }] }, HERE);
  assert.equal(whyNotSpec(JSON.parse(JSON.stringify(s))), '');
  assert.match(whyNotSpec({ type: 'FeatureCollection' }), /not a saved/); assert.match(whyNotSpec(null), /not a saved/);
  assert.match(whyNotSpec({ ...s, version: 99 }), /newer/); assert.match(whyNotSpec({ ...s, ways: [] }), /no roads/);
});

test('the cache key rounds, and no cache is no problem', async () => {
  assert.equal(keyOf({ lat: 10.780041, lon: 106.690039, radius: 352 }), '10.7800,106.6900,350');
  assert.equal(await recall(HERE), null, 'there is no database here');
  await remember(HERE, {});
});

// ---- the picker

test('the circle stays between 150 and 600 m and says how large it is', () => {
  assert.deepEqual([3, 154, 155, 349, 1e6].map(clampRadius), [150, 150, 160, 350, 600]);
  assert.equal(readout(350), 'Radius: 350m • Area: 0.38 km²');
});

test('coordinates can be typed in', () => {
  assert.deepEqual(parsePoint('10.7769, 106.7009'), { lat: 10.7769, lon: 106.7009 });
  assert.deepEqual(parsePoint(' -33.86 151.21 '), { lat: -33.86, lon: 151.21 });
  for (const no of ['Shibuya', '10 Downing Street', '95, 10', '10, 200', '10.5']) assert.equal(parsePoint(no), null, no);
});

test('a place without a name is called after its main street', () => {
  const way = (kind, name, n = 2) => ({ kind, name, pts: Array(n * 2).fill(0) });
  assert.equal(nameFor({ ways: [way('residential', 'Alley', 9), way('primary', 'Boulevard'), way('motorway', undefined)] }), 'Boulevard');
  assert.equal(nameFor({ lat: 1.23456, lon: -7.5, ways: [way('residential')] }), '1.2346, -7.5000');
});

// ---- before and after

test('a change is good or bad depending on the number', () => {
  const [speed, flow, delay, jam] = KPIS;
  assert.deepEqual(change(speed, 22.4, 20), { text: '▲ +2.4 (+12%)', good: 1 });
  assert.deepEqual(change(delay, 12, 10), { text: '▲ +2.0 (+20%)', good: -1 });
  assert.deepEqual(change(delay, 5, 10), { text: '▼ −5.0 (−50%)', good: 1 });
  assert.deepEqual(change(jam, 30, 18), { text: '▲ +12 pts', good: -1 });
  assert.deepEqual(change(flow, 60.2, 60), { text: 'no change', good: 0 });
  assert.deepEqual(change(flow, 5, 0), { text: '▲ +5', good: 1 }, 'no per cent of nothing');
  assert.deepEqual(readings({ speed: 1, flow: 2, delay: 3, congested: 0.25, span: 30 }), { speed: 1, flow: 2, delay: 3, congested: 25 });
});

// ---- mini-map

test('the mini-map points at the same place both ways, also when turned', () => {
  const m = Object.create(MiniMap.prototype);
  for (const f of [{ x: 0, y: 0, reach: 356, turn: 0 }, { x: 40, y: -90, reach: 200, turn: 1.1 }]) {
    for (const [x, y] of [[0, 0], [100, 30], [-60, 150]]) { const p = m.toWorld(...m.toDisc(x, y, f), f); near(p.x, x, 1e-9); near(p.y, y, 1e-9); }
  }
  const north = { x: 0, y: 0, reach: 356, turn: 0 }, [u, v] = m.toDisc(0, 356, north);
  near(u, 98, 1e-9); near(v, 0, 1e-9, 'north is at the top');
  near(m.toDisc(356, 0, north)[0], 196, 1e-9, 'east is on the right');
});

test('turned with the camera, what lies ahead is at the top', () => {
  const m = Object.create(MiniMap.prototype);
  // The camera's third axis points backwards; looking east (+x) it is (-1, 0, 0).
  for (const [east, north] of [[1, 0], [0, 1], [-0.6, 0.8]]) {
    m.app = { rig: { mode: 'fly' }, camera: { position: { x: 10, y: 5, z: -20 }, matrixWorld: { elements: [0, 0, 0, 0, 0, 0, 0, 0, -east, 0, north, 0] } } };
    Object.assign(m, { heading: true, reach: 350, mid: { x: 0, y: 0 } });
    const f = m.frame(), [u, v] = m.toDisc(10 + east * 50, 20 + north * 50, f);
    near(u, 98, 1e-9, 'straight up'); assert.ok(v < 98);
  }
});

// ---- streets that were changed

test('lanes are counted from the middle, also on a street turned round', () => {
  const r = (more) => ({ e: { id: 4, lanes: 3, ...more } });
  assert.deepEqual(openLanes(r(), undefined, 4), [true, true, true]);
  assert.deepEqual(openLanes(r(), { kerb: [1, 0], centre: [0, 0] }, 4), [true, true, false]);
  assert.deepEqual(openLanes(r(), { kerb: [0, 0], centre: [1, 0] }, 4), [false, true, true]);
  assert.deepEqual(openLanes(r({ id: 9 }), { kerb: [2, 1], centre: [0, 0] }, 4), [true, true, false], 'the other carriageway has its own');
  assert.deepEqual(openLanes(r({ id: 12, reverses: 4 }), { kerb: [1, 0], centre: [0, 0] }, 4), [false, true, true], 'its kerb lane is now the inner one');
});

test('where traffic keeps left, right of travel is measured the other way', () => {
  const e = { len: 100, width: 7, pts: [0, 0, 0, Math.PI / 2, 0, 50, 0, Math.PI / 2, 0, 100, 0, Math.PI / 2] };  // northbound
  const right = new Ribbon(e, 1), left = new Ribbon(e, -1);
  near(right.at(30, 2).x, 2, 1e-9); near(left.at(30, 2).x, -2, 1e-9, 'the kerb is on the left');
  for (const r of [right, left]) for (const d of [-3, 0, 2.5]) { const p = r.at(42, d), q = r.project(p.x, p.y); near(q.s, 42, 1e-9); near(q.d, d, 1e-9); }
});

// ---- buildings

const flat = (...p) => ({ pts: p });
const away = () => 100;

test('buildings stand on their outlines', () => {
  const b = fit({ ...flat(0, 0, 20, 0, 20, 10, 0, 10), h: 12 }, away, 350);
  assert.deepEqual(b.pts, [[0, 0], [20, 0], [20, 10], [0, 10]]); assert.equal(b.h, 12); assert.equal(b.y0, 0);
  const turned = fit(flat(0, 10, 20, 10, 20, 0, 0, 0), away, 350);
  assert.ok(area(turned.pts) > 0, 'always counter-clockwise');
  assert.equal(turned.h, fit(flat(0, 10, 20, 10, 20, 0, 0, 0), away, 350).h, 'the same guess every time');
  assert.equal(fit(flat(0, 0, 1, 0, 1, 1), away, 350), null, 'a sentry box');
  assert.equal(fit(flat(500, 0, 520, 0, 520, 10), away, 350), null, 'outside the circle');
  for (let i = 0; i < 300; i++) { const h = guessHeight(i * i, i * 77); assert.ok(h >= 6 && h <= 18, `${h}`); }
});

test('no building stands on the road', () => {
  const road = (x) => Math.abs(x) - 5;                       // a street along the y axis, 10 m wide
  const b = fit({ ...flat(3, 0, 30, 0, 30, 20, 3, 20), h: 15 }, road, 350);
  assert.equal(b.y0, 0);
  for (const [x] of b.pts) assert.ok(road(x) >= 0.1, `corner ${x.toFixed(2)} m from the middle of the road`);
  const across = { ...flat(-30, 0, 30, 0, 30, 20, -30, 20), h: 30 };
  assert.ok(fit(across, road, 350).y0 > 5, 'one that spans the street leaves room below');
  assert.equal(fit({ ...across, h: 8 }, road, 350), null, 'or is not built when it is too low for that');
  assert.ok(inside([[0, 0], [4, 0], [4, 4], [0, 4]], 2, 2) && !inside([[0, 0], [4, 0], [4, 4], [0, 4]], 5, 2));
});

test('all buildings become one mesh that faces outwards', () => {
  const list = [fit({ ...flat(0, 0, 20, 0, 20, 10, 0, 10), h: 12 }, away, 350), fit({ ...flat(40, 0, 70, 0, 70, 30, 55, 10, 40, 30), h: 40 }, away, 350)];
  const g = buildingGeometry(list), p = g.attributes.position.array, n = g.attributes.normal.array;
  assert.ok(p.length > 0 && p.every(Number.isFinite));
  assert.equal(p.length, n.length);
  let top = 0, wrong = 0;
  for (let i = 0; i < p.length; i += 9) {
    const a = [p[i + 3] - p[i], p[i + 4] - p[i + 1], p[i + 5] - p[i + 2]], b = [p[i + 6] - p[i], p[i + 7] - p[i + 1], p[i + 8] - p[i + 2]];
    const c = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    if (c[0] * n[i] + c[1] * n[i + 1] + c[2] * n[i + 2] < -1e-6) ++wrong;
    top = Math.max(top, p[i + 1], p[i + 4], p[i + 7]);
  }
  assert.equal(wrong, 0, 'triangles that face the wrong way');
  assert.ok(top >= 40 && top < 48, `highest point ${top}`);
});

// ---- keys

test('no key does two things, and every tool shows the key it really has', () => {
  const seen = new Map();
  for (const k of KEYS) for (const code of k.codes ?? []) {
    const id = `${k.ctrl ? 'Ctrl+' : ''}${k.shift ? 'Shift+' : ''}${code}`;
    assert.ok(!seen.has(id), `${id}: ${seen.get(id)} and ${k.text ?? k.action ?? k.hold}`);
    seen.set(id, k.text ?? k.action ?? k.hold);
  }
  const code = { Esc: 'Escape', Del: 'Delete' };
  for (const t of TOOLS) {
    if (!t.key) continue;
    const first = t.key[0], k = KEYS.find((b) => b.codes?.includes(code[t.key] ?? (/\d/.test(first) ? 'Digit' + first : 'Key' + t.key)) && !b.ctrl);
    assert.ok(k, `${t.name}: ${t.key}`);
    if (k.action === 'tool') assert.equal(k.arg, t.id);
  }
});
