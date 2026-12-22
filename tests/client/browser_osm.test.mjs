// Real places as a player meets them: the picker, the photo on the ground, road
// surgery, destinations, rescues, the mini-map, files. The program and Chrome are
// real; the internet is fakenet.mjs, so nothing here depends on public servers.
import { after, before } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import path from 'node:path';
import { FakeNet, town } from './fakenet.mjs';
import { it, play, skip, wait } from './player.mjs';
import { Local, lonOfTile, latOfTile, mosaic } from '../../web_3d/osm/geo.js';

const net = new FakeNet();
let page, problems, shot, get, until, look, onScreen, at, click, drag, eye, vehicles, button, slide, load, empty, pause, close;
before(async () => {
  if (!skip) ({ page, problems, shot, get, until, look, onScreen, at, click, drag, eye, vehicles, button, slide, load, empty, pause, close } = await play(['--scenario', 'osm_hcmc'], (p) => net.attach(p)));
}, { timeout: 60000 });
after(() => close?.());

const key = (k) => page.keyboard.press(k);
const text = (sel) => page.locator(sel).textContent();
// A straight street of a real place, long enough to work on, with its middle on the screen.
const street = async (test = 'true') => {
  const s = await get(`(() => { const r = app.map.streets.find((r) => r.e.len > 70 && r.e.len < 260 && r.e.start >= 0 && r.e.end >= 0 && Math.abs(r.at(5).yaw - r.at(r.e.len - 5).yaw) < 0.1 && (${test})); return r && { id: app.map.streetOf(r.e.id), edge: r.e.id, lanes: r.e.lanes, len: r.e.len, twin: r.e.twin, name: r.e.name, from: r.at(r.e.len * 0.3), mid: r.at(r.e.len / 2), to: r.at(r.e.len * 0.7) }; })()`);
  assert.ok(s, `a street with ${test}`);
  await look(s.mid.x + 1, s.mid.y - 30, 75, s.mid.x, s.mid.y, 0);
  return s;
};

it('opens a real place with its photo', async () => {
  assert.equal(await text('#scene-name'), 'Turtle Lake Roundabout, Ho Chi Minh City');
  await until('app.credit', 'the photo', 15000);
  assert.match(await text('#credit'), /© OpenStreetMap contributors.*Esri/);
  assert.equal(await get('app.ground'), 'hybrid', 'photo with asphalt is where a real place starts');
  assert.ok(net.count('arcgisonline') <= 36, `${net.count('arcgisonline')} tiles`);
  assert.equal(net.count('overpass'), 0, 'a bundled place needs no map server');
  assert.ok(await get('app.city.houses.children[0].geometry.attributes.position.count') > 20000, 'houses');
  assert.ok(await get('app.renderer.info.render.calls') < 110, 'few draw calls');
  assert.equal(await text('#k-overlap'), '0');
  await until('app.playback.out.count > 25', 'traffic without any setting up', 20000);
  await shot('osm-open');
});

it('lays the photo on the roads to within a metre', async () => {
  // The edges of the fake tiles are known places on Earth. Where are they on the ground?
  const place = await get('({ ...app.world.place })'), local = new Local(place.lat, place.lon), half = place.radius + 45, m = mosaic(local, half);
  const line = await get(`app.shot.job.then((p) => { const n = p.canvas.width, g = Object.assign(document.createElement('canvas'), { width: n, height: n }).getContext('2d', { willReadFrequently: true }); g.drawImage(p.canvas, 0, 0); return { n, half: p.half, zoom: p.zoom, col: [...g.getImageData(0, 5, n, 1).data].filter((_, i) => i % 4 === 0), row: [...g.getImageData(5, 0, 1, n).data].filter((_, i) => i % 4 === 0) }; })`);
  assert.equal(line.half, half);
  assert.equal(line.zoom, m.z);
  const jumps = (a) => a.flatMap((v, i) => (i && (v > 130) !== (a[i - 1] > 130) ? [i / line.n * 2 * half - half] : []));
  const xs = Array.from({ length: m.nx - 1 }, (_, i) => local.x(lonOfTile(m.x0 + i + 1, m.z))), ys = Array.from({ length: m.ny - 1 }, (_, i) => -local.y(latOfTile(m.y0 + i + 1, m.z)));
  let worst = 0;
  for (const [seen, real] of [[jumps(line.col), xs], [jumps(line.row), ys]]) {
    assert.equal(seen.length, real.length, 'every tile edge is there');
    seen.forEach((v, i) => { worst = Math.max(worst, Math.abs(v - real[i])); });
  }
  assert.ok(worst < 0.8, `off by ${worst.toFixed(2)} m`);
  // And the shader puts the picture where the canvas says: its box is the one the roads use.
  assert.equal(await get('app.city.plan.half'), half);
});

it('changes ground and buildings with one key', async () => {
  await look(-90, -140, 90, 0, 0, 0);
  for (const [mode, label] of [['photo', 'Satellite'], ['drawn', 'Stylized'], ['hybrid', 'Hybrid']]) {
    await key('m');
    assert.equal(await get('app.ground'), mode);
    assert.equal(await get('app.hud.groundButton.children[1].textContent'), label);
    await wait(150);
    await shot(`osm-ground-${mode}`);
  }
  for (const [how, seen] of [['glass', true], ['hidden', false], ['solid', true]]) {
    await key('b');
    assert.equal(await get('app.buildings'), how);
    assert.equal(await get('app.city.houses.visible'), seen);
    await wait(100);
    await shot(`osm-buildings-${how}`);
  }
});

it('closes a lane, turns a street round, and takes it back', async () => {
  await key('l');
  const s = await street('r.e.lanes >= 3 && r.e.twin < 0');
  await at(s.mid.x, s.mid.y, s.mid.z);
  assert.ok(await get('app.overlays.edit.children.length') > 0, 'the street lights up under the pointer');
  await click(s.mid.x, s.mid.y, s.mid.z);
  assert.equal(await get('app.selected?.road'), s.id);
  assert.equal(await text('#card h2'), s.name);
  await shot('osm-road-card');
  const cones = () => get('app.items.obstacles.length'), none = await cones();
  await button('card', 'Open').last().click();                                                     // the kerb lane
  await until(`app.map.changes.get(${s.id})?.kerb[0] === 1`, 'the lane closed');
  await until(`app.items.obstacles.length > ${none} + 5`, 'cones by themselves', 20000);
  assert.equal(await page.locator('#card .lane.shut').count(), 1);
  await shot('osm-lane-closed');
  await slide('card', 'Speed limit', 25);
  await until(`Math.round(app.map.ribbons[${s.edge}].e.speed * 3.6) === 25`, 'a lower limit');
  await button('card', /^Reversed/).click();
  await until(`app.map.changes.get(${s.id})?.flow === 2`, 'the street turned round');
  for (let k = 0; k < 3; k++) { await key('Control+z'); await wait(150); }
  await until(`!app.map.changes.get(${s.id})?.flow && !app.map.changes.get(${s.id})?.kerb[0] && app.items.obstacles.length === ${none}`, 'all three taken back');
  for (let k = 0; k < 3; k++) { await key('Control+y'); await wait(150); }
  await until(`app.map.changes.get(${s.id})?.flow === 2`, 'and done again');
  await button('time', '8x').click();
  await until(`app.map.streets.some((r) => r.e.reverses === ${s.edge})`, 'traffic the other way once it has run empty', 60000);
  await button('time', '1x').click();
  await shot('osm-reversed');
  for (let k = 0; k < 3; k++) { await key('Control+z'); await wait(150); }
  assert.equal(await text('#k-overlap'), '0');
  await key('Escape'); await key('Escape');
});

it('gives a junction yield signs and lights, and forbids a turn', async () => {
  await key('l');
  const j = await get('(() => { const j = app.map.world.junctions.find((j) => j.signal >= 0 && !j.roundabout && j.approaches.length >= 2 && Math.hypot(j.x, j.y) < 220); return { id: j.id, x: j.x, y: j.y, signal: j.signal }; })()');
  await look(j.x + 1, j.y - 30, 70, j.x, j.y, 0);
  const roads = await get('app.signals.heads.length');
  await get(`app.select({ junction: ${j.id} })`);
  await until("[...document.querySelectorAll('#card button')].some((b) => b.textContent === 'Yield signs')", 'its card');
  await shot('osm-junction-card');
  await button('card', 'Yield signs').click();
  await until(`app.map.world.junctions[${j.id}].signal < 0 && app.signals.heads.length < ${roads}`, 'the lights gone, on the road too');
  const first = await page.locator('#card .rule').first().textContent();
  await page.locator('#card .rule').first().click();
  await until(`document.querySelector('#card .rule').textContent !== '${first}'`, 'another order of priority');
  await button('card', 'Traffic lights').click();
  await until(`app.map.world.junctions[${j.id}].signal >= 0 && app.signals.heads.length === ${roads}`, 'lights again');
  await until(`app.status.signals.length > 0 && app.status.signals[app.map.world.junctions[${j.id}].signal]`, 'and they run');
  await slide('card', 'Green, every phase', 22);
  await until(`app.status.signals[app.map.world.junctions[${j.id}].signal].greens.every((g) => g === 22)`, 'longer greens');
  const turn = page.locator('#card .turns button').first();
  await turn.click();
  await until('app.map.bans.size === 1', 'the turn forbidden');
  await until("document.querySelector('#card .turns button.shut')", 'and marked');
  for (let k = 0; k < 4; k++) { await key('Control+z'); await wait(150); }
  await until('app.map.bans.size === 0', 'allowed again');
  await key('Escape'); await key('Escape');
});

it('paints a destination that vehicles visit', async () => {
  await key('j');
  const s = await street('r.e.lanes >= 2 && r.e.len > 90');
  await drag([s.from.x, s.from.y, s.from.z], [s.to.x, s.to.y, s.to.z]);
  assert.ok(await get('!!app.ghosts.pad'), 'a preview while dragging');
  await shot('osm-magnet-ghost');
  await page.mouse.up();
  await until('app.selected?.magnet && app.items.magnets.size === 1', 'the place and its card');
  await button('card', 'School Gate').click();
  await slide('card', 'Pull weight', 90);
  await slide('card', 'Drop-off pause', 3);
  const label = page.locator('#card input[type="text"]');
  await label.fill('Trường học');
  await key('Enter');
  await until("(() => { const m = [...app.items.magnets.values()][0].magnet; return m.kind === 'school' && m.pull === 0.9 && m.pause === 3 && m.label === 'Trường học'; })()", 'the settings');
  await button('time', '8x').click();
  await until("Number([...document.querySelectorAll('#card dd')][0].textContent) >= 2", 'arrivals', 60000);
  await button('time', '1x').click();
  await wait(300);
  await shot('osm-magnet');
  assert.equal(await text('#k-overlap'), '0');
  await button('card', 'Delete destination').click();
  await until('app.items.magnets.size === 0', 'the place gone');
  await key('Escape');
});

it('sends an ambulance and follows it', async () => {
  await key('u');
  assert.match(await text('#hint'), /click where it starts/);
  const [a, b] = await get(`(() => {
    const far = (r) => { const p = r.at(r.e.len / 2); return Math.hypot(p.x, p.y); }, list = app.map.streets.filter((r) => r.e.len > 50 && r.e.end >= 0), dead = new Set();
    const routes = (from, to) => { const seen = new Set([from.e.id]), q = [from]; for (const r of q) { if (r === to) return q.length; for (const l of r.e.links) { const n = app.map.ribbons[app.map.ribbons[l.to].e.to]; if (!seen.has(n.e.id)) { seen.add(n.e.id); q.push(n); } } } return 0; };
    let best = null; for (const x of list) for (const y of list) { const p = x.at(x.e.len / 2), q = y.at(y.e.len / 2), d = Math.hypot(p.x - q.x, p.y - q.y); if (d > 150 && d < 260 && routes(x, y) && (!best || d > best.d)) best = { d, a: p, b: q }; }
    return [best.a, best.b]; })()`);
  const mid = { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 };
  await look(mid.x + 1, mid.y - 40, 300, mid.x, mid.y, 0);
  await click(a.x, a.y, a.z);
  assert.match(await text('#hint'), /click the destination/);
  await at(b.x, b.y, b.z);
  await shot('osm-dispatch-ghost');
  await click(b.x, b.y, b.z);
  await until("document.getElementById('toasts').textContent.includes('Ambulance Dispatched')", 'the message');
  await until('app.status.missions.length === 1 && app.overlays.routes.size === 1', 'the call and its route on the road');
  assert.ok(await page.locator('.mission').isVisible());
  const { distance, id } = await get('app.status.missions[0]');
  await wait(400);
  await shot('osm-dispatch');
  await page.locator('#toasts').getByRole('button', { name: 'Ride Chase Cam' }).click();
  await wait(900);
  assert.equal((await eye()).mode, 'chase');
  assert.equal(await get('app.selected.vehicle'), id);
  await shot('osm-ambulance-chase');
  await until(`app.status.missions[0].distance < ${distance} - 30`, 'getting closer', 30000);
  assert.match(await page.locator('.mission dl').textContent(), /Response time\d+:\d\dDistance remaining\d/);
  await button('time', '8x').click();
  await until("app.status.missions[0]?.phase === 'arrived' || document.getElementById('toasts').textContent.includes('arrived after')", 'the arrival', 60000);
  await button('time', '1x').click();
  await key('Escape'); await key('Escape');
});

it('compares with a pinned baseline', async () => {
  await button('time', '8x').click();
  await until('app.hud.baseline.span >= 29', 'half a minute of numbers', 30000);
  await page.click('#pin');
  assert.equal(await text('#pin'), 'Unpin Baseline');
  assert.equal(await page.locator('.delta:visible').count(), 4);
  const pinned = await get('({ ...app.hud.baseline.pinned })');
  await slide('conditions', 'Traffic Intensity', 100);
  await until("[...document.querySelectorAll('.delta')].some((d) => /^[▲▼] [+−][\\d.]+/.test(d.textContent) && /good|bad/.test(d.className))", 'a change in colour', 60000);
  assert.deepEqual(await get('({ ...app.hud.baseline.pinned })'), pinned, 'the pinned numbers stay');
  await shot('osm-baseline');
  await page.click('#pin');
  assert.equal(await page.locator('.delta:visible').count(), 0);
  await slide('conditions', 'Traffic Intensity', 50);
  await button('time', '1x').click();
});

it('flies by the mini-map', async () => {
  await look(0, -120, 100, 0, 0, 0);
  const box = await page.locator('#radar canvas').boundingBox(), aim = [box.x + box.width * 0.7, box.y + box.height * 0.35];
  const want = await get(`app.radar.toWorld(${0.7 * 196}, ${0.35 * 196})`);
  await page.mouse.click(...aim);
  await wait(800);
  const p = await onScreen(want.x, want.y);
  assert.ok(Math.hypot(p.x - 720, p.y - 405) < 25, `the place is ${Math.hypot(p.x - 720, p.y - 405).toFixed(0)} px from the middle`);
  await page.mouse.move(...aim); await page.mouse.down(); await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2, { steps: 10 }); await page.mouse.up(); await wait(500);
  const q = await onScreen(0, 0);
  assert.ok(Math.hypot(q.x - 720, q.y - 405) < 30, 'dragging takes the camera along');
  await page.locator('#radar').getByRole('button', { name: 'N', exact: true }).click();
  assert.equal(await get('app.radar.heading'), true);
  await look(100, 0, 60, 0, 0, 0); await wait(200);                                                // looking west: west is up
  const up = await get('(() => { const r = app.radar, a = r.toWorld(98, 98), b = r.toWorld(98, 20); return [b.x - a.x, b.y - a.y]; })()');
  assert.ok(up[0] < -50 && Math.abs(up[1]) < 5, `up on the map is ${up.map(Math.round)}`);
  await shot('osm-minimap-heading');
  await page.locator('#radar').getByRole('button', { name: '▲', exact: true }).click();
  await key('n');
  assert.ok(await get("document.getElementById('radar').classList.contains('folded')"));
  await key('n');
});

it('stays clean at night and in the rain', async () => {
  await look(-70, -110, 45, 0, 0, 0);
  await button('conditions', 'Night').click(); await wait(1700);
  await shot('osm-night');
  await button('conditions', 'Rain').click(); await wait(2200);
  await shot('osm-night-rain');
  await button('conditions', 'Day').click(); await button('conditions', 'Dry').click(); await wait(1700);
});

// ---- the picker

const pick = async () => { await page.click('#pick-button'); await until("!document.getElementById('picker').hidden", 'the world map'); };
const build = async () => { await page.click('#pick-build'); };
const arrived = (what, ms = 25000) => until("document.getElementById('picker').hidden && document.getElementById('veil').classList.contains('gone') && !app.world.id.startsWith('osm_')", what, ms);

it('draws a circle on the world map', async () => {
  await pick();
  assert.equal(await page.locator('#picker .presets button').count(), 3);
  assert.equal(await text('#pick-readout'), 'Radius: 350m • Area: 0.38 km²');
  await shot('picker');
  const c = { x: 720, y: 360 }, scale = await get('(() => { const v = app.picker.view, c = Math.cos(v.lat * Math.PI / 180); return 2 * Math.PI * 6378137 * c / (256 * 2 ** v.zoom); })()');
  await page.mouse.move(c.x + 140, c.y + 60); await page.mouse.down(); await page.mouse.move(c.x + 140 + 250 / scale, c.y + 60, { steps: 6 }); await page.mouse.up();
  const drawn = await get('({ ...app.picker.circle })');
  assert.ok(Math.abs(drawn.radius - 250) <= 10, `drawn ${drawn.radius} m`);
  assert.match(await text('#pick-readout'), /^Radius: 2[456]0m • Area: 0\.(19|20|21) km²$/);
  const mid = await get('app.picker.toPage(app.picker.circle.lat, app.picker.circle.lon)');
  assert.ok(Math.hypot(mid[0] - c.x - 140, mid[1] - c.y - 60) < 2, 'the middle is where the drag began');
  // By its middle, by its edge, and with the slider.
  await page.mouse.move(mid[0], mid[1]); await page.mouse.down(); await page.mouse.move(mid[0] - 90, mid[1] - 40, { steps: 5 }); await page.mouse.up();
  const to = await get('app.picker.toPage(app.picker.circle.lat, app.picker.circle.lon)');
  assert.ok(Math.hypot(to[0] - mid[0] + 90, to[1] - mid[1] + 40) < 3, 'moved by the middle');
  const r = await get('app.picker.circle.radius');
  await page.mouse.move(to[0] + r / scale, to[1]); await page.mouse.down(); await page.mouse.move(to[0] + 2000 / scale, to[1], { steps: 5 }); await page.mouse.up();
  assert.equal(await get('app.picker.circle.radius'), 600, 'never larger than 600 m');
  assert.ok(await page.locator('#picker .badge').isVisible(), 'and a warning about large areas');
  const input = page.locator('#picker input[type="range"]');
  await input.evaluate((el) => { el.value = 150; el.dispatchEvent(new Event('input', { bubbles: true })); });
  assert.match(await text('#pick-readout'), /^Radius: 150m • Area: 0\.07 km²$/);
  assert.equal(await page.locator('#picker .badge').isVisible(), false);
  assert.equal(await get('app.act.length > 0 && app.ground'), 'hybrid');
  await page.locator('#picker canvas').focus();
  await key('m'); await key('b');
  assert.deepEqual(await get('[app.ground, app.buildings]'), ['hybrid', 'solid'], 'keys do not reach the city behind');
});

it('finds places by name and by coordinates', async () => {
  const box = page.locator('#picker input[type="search"]');
  await box.fill('arc de triomphe'); await key('Enter');
  await page.locator('#picker .found button', { hasText: 'Place Charles de Gaulle' }).click();
  assert.deepEqual(await get('[app.picker.circle.lat, app.picker.circle.lon]'), [48.8738, 2.295]);
  assert.equal(net.count('nominatim'), 1);
  net.search = () => null;
  await box.fill('nowhere'); await key('Enter');
  await until("document.querySelector('#picker .found').textContent.includes('cannot be reached')", 'an explanation');
  await box.fill('48.8738, 2.2950'); await key('Enter');
  assert.deepEqual(await get('[app.picker.circle.lat, app.picker.circle.lon, app.picker.circle.radius]'), [48.8738, 2.295, 150]);
  await button('picker', 'Satellite').click();
  await wait(300);
  assert.equal(await get("app.picker.credit.textContent.includes('Esri')"), true);
  await button('picker', 'Map').click();
});

it('explains a busy server, tries the next, and can be called off', async () => {
  net.overpass = (q, host) => ({ status: 429, body: `${host} busy` });
  const before = net.count('overpass');
  await page.locator('#picker input[type="range"]').evaluate((el) => { el.value = 300; el.dispatchEvent(new Event('input', { bubbles: true })); });
  await build();
  await until("document.querySelector('#picker .job').textContent.includes('No map server could answer')", 'what went wrong');  // the steps name busy servers too
  assert.match(await text('#picker .job'), /is limiting requests/);
  assert.ok(net.count('overpass') - before >= 3, 'every mirror was asked');
  await shot('picker-busy');
  // A server that never answers: Cancel stops waiting at once.
  net.overpass = () => new Promise(() => {});
  await button('picker', 'Try again').click();
  await until("document.querySelector('#pick-cancel')", 'the steps');
  assert.match(await text('#picker .job'), /Fetching OSM geometry\.\.\..*Cleaning road graph & portals\.\.\..*Stitching satellite imagery\.\.\..*Building 3D city\.\.\./);
  await shot('picker-steps');
  await page.click('#pick-cancel');
  assert.equal(await page.locator('#picker .job').isVisible(), false);
  assert.ok(await page.locator('#pick-build').isVisible(), 'back at the map');
  assert.equal(await get('app.world.id'), 'osm_hcmc', 'the city behind has not changed');
});

it('builds the place in the circle', async () => {
  // The first mirror is out, the second answers.
  let asked = 0;
  net.overpass = (q) => { const [, , lat, lon] = /around:(\d+),([-\d.]+),([-\d.]+)/.exec(q); return ++asked === 1 ? { status: 504, body: 'busy' } : { json: town(+lat, +lon) }; };
  await build();
  await arrived('the new city');
  assert.equal(await text('#scene-name'), 'Long Street');
  assert.deepEqual(await get('[app.world.place.lat, app.world.place.lon, app.world.place.radius, app.map.side]'), [48.8738, 2.295, 300, 1]);
  assert.equal(await get("new Set(app.map.streets.map((r) => r.e.name)).size"), 3, 'three streets');
  assert.ok(await get('app.map.world.signals.length') === 1, 'lights where the map has them');
  assert.equal(await get('app.city.blocks.length'), 5, 'five houses');
  await until('app.playback.out.count > 3', 'traffic comes in by itself', 20000);
  await shot('picked-town');
  // A second visit comes from this browser.
  await load('osm_berlin');
  await pick();
  await page.locator('#picker input[type="search"]').fill('48.8738, 2.2950'); await key('Enter');
  await page.locator('#picker input[type="range"]').evaluate((el) => { el.value = 300; el.dispatchEvent(new Event('input', { bubbles: true })); });
  const n = net.count('overpass');
  await build();
  await arrived('the city again');
  assert.equal(net.count('overpass'), n, 'without asking a map server');
});

// ---- files

let saved;
it('saves a place with its changes and opens it again', async () => {
  const s = await get("(() => { const r = app.map.streets.find((r) => r.e.name === 'Long Street' && r.e.len > 60); return { id: app.map.streetOf(r.e.id), edge: r.e.id }; })()");
  assert.ok((await get(`app.conn.send('lane', { edge: ${s.edge}, lane: 1, open: false })`)).ok);
  assert.ok((await get(`app.conn.send('magnet', { edge: ${s.edge}, s0: 5, s1: 45, kind: 'mall' })`)).ok);
  await until('app.items.magnets.size === 1', 'a destination');
  const [file] = await Promise.all([page.waitForEvent('download'), button('files', 'Save').click()]);
  assert.equal(file.suggestedFilename(), 'long-street.json');
  saved = path.join(tmpdir(), `sandbox-map-${process.pid}.json`);
  await file.saveAs(saved);
  const spec = JSON.parse(readFileSync(saved, 'utf8'));
  assert.deepEqual([spec.format, spec.lat, spec.lon, spec.radius], ['traffic-sandbox-map', 48.8738, 2.295, 300]);
  assert.match(spec.credit, /OpenStreetMap/);
  await load('osm_berlin');
  await page.locator('#files input[type="file"]').setInputFiles(saved);
  await arrived('the saved place');
  await until(`app.items.magnets.size === 1 && app.map.changes.get(${s.id})?.kerb[0] === 1`, 'with its changes');
  assert.deepEqual(await get('[...app.items.magnets.values()].map((m) => m.magnet.kind)'), ['mall']);
});

it('opens a dropped file and refuses a strange one', async () => {
  await load('osm_berlin');
  const drop = async (body, name) => {
    const data = await page.evaluateHandle(([t, n]) => { const d = new DataTransfer(); d.items.add(new File([t], n, { type: 'application/json' })); return d; }, [body, name]);
    await page.dispatchEvent('body', 'dragover', { dataTransfer: data });
    assert.ok(await page.locator('#dropzone').isVisible());
    await page.dispatchEvent('body', 'drop', { dataTransfer: data });
  };
  await drop('{"hello":1}', 'x.json');
  await until("document.getElementById('toasts').textContent.includes('not a saved sandbox map')", 'a polite no');
  assert.equal(await get('app.world.id'), 'osm_berlin');
  await drop(readFileSync(saved, 'utf8'), 'mine.json');
  await arrived('the dropped place');
  assert.equal(await text('#scene-name'), 'Long Street');
});

it('works without the internet', async () => {
  net.photo = net.streets = net.overpass = net.search = () => null;
  await get('(app.shot = null, 0)');
  await load('osm_shibuya');
  await until("document.getElementById('toasts').textContent.includes('No aerial photo')", 'a word about the photo', 20000);
  assert.equal(await get('app.map.side'), -1, 'Tokyo drives on the left');
  assert.equal(await get('app.hud.groundButton.children[1].textContent'), 'Stylized');
  // Seen from above, vehicles keep to the left of the middle of two-way streets, and none
  // drives against one. Whoever only crosses the end of a street does not count.
  const count = '(() => { const f = app.playback.out.f; let left = 0, right = 0; for (let i = 0; i < app.playback.out.count; i++) { const o = i * 12, on = app.map.locate(f[o], f[o + 1]); if (!on) continue; const r = app.map.ribbons[on.edge]; if (r.e.twin === undefined || r.e.twin < 0) continue; const t = app.map.ribbons[r.e.twin].project(f[o], f[o + 1]), yaw = f[o + 3], q = app.map.ribbons[r.e.twin].at(t.s), along = Math.cos(yaw - r.at(on.s).yaw); if (Math.abs(along) < 0.9) continue; if (along < 0) { right++; continue; } const side = Math.cos(yaw) * (q.y - f[o + 1]) - Math.sin(yaw) * (q.x - f[o]); side < 0 ? left++ : right++; } return { left, right }; })()';
  await until(`${count}.left + ${count}.right > 9`, 'traffic on two-way streets', 60000);
  const sides = await get(count);
  assert.ok(sides.left > 5 && sides.right === 0, JSON.stringify(sides));
  await shot('osm-offline');
  await pick();
  await page.locator('#picker input[type="search"]').fill('-33.8587, 151.2140'); await key('Enter');  // somewhere no tile is kept from
  await until("[...document.querySelectorAll('#picker .away')].some((e) => !e.hidden)", 'the map says so too', 15000);
  await page.locator('#picker .presets button').first().click();
  await until("app.world.id === 'osm_hcmc' && document.getElementById('picker').hidden && document.getElementById('veil').classList.contains('gone')", 'a ready-made place', 20000);
  net.quiet();
});

it('fits a real place in small windows', async () => {
  for (const [width, height] of [[1920, 1080], [1440, 810], [1400, 700], [1280, 720], [1024, 700], [700, 900]]) {
    await page.setViewportSize({ width, height }); await wait(400);
    await shot(`osm-size-${width}`);
    assert.match(await text('#credit'), /OpenStreetMap/);
    assert.equal((await text('#credit')).match(/OpenStreetMap/g).length, 1);
    const boxes = await get(`['place', 'kpis', 'pin', 'views', 'radar', 'tools', 'conditions', 'time', 'cameras', 'credit', 'hint'].map((id) => { const r = document.getElementById(id).getBoundingClientRect(), side = document.getElementById('side').getBoundingClientRect(); return { id, l: r.left, t: r.top, r: r.right, b: id === 'conditions' ? Math.min(r.bottom, side.bottom) : r.bottom }; })`);
    for (const a of boxes) {
      assert.ok(a.l >= 0 && a.r <= width + 0.5 && a.t >= 0 && a.b <= height + 0.5, `${a.id} is off the ${width} px window`);
      for (const b of boxes) if (a.id < b.id) assert.ok(a.r <= b.l || b.r <= a.l || a.b <= b.t || b.b <= a.t, `${a.id} covers ${b.id} at ${width} px`);
    }
  }
  await page.setViewportSize({ width: 1440, height: 810 });
});

it('printed no errors on the way', () => {
  assert.deepEqual(problems.filter((p) => !/Failed to load resource/.test(p)), []);
});
