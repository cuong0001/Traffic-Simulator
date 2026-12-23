// The whole program as a player meets it: cameras, tools, time, weather, the test
// tracks. Real places have their own file, browser_osm.test.mjs.
import { after, before } from 'node:test';
import assert from 'node:assert/strict';
import { it, play, skip, wait } from './player.mjs';

let page, server, problems, shot, get, until, look, onScreen, at, click, drag, eye, away, hold, vehicles, button, slide, load, empty, pause, close;
before(async () => {
  if (!skip) ({ page, server, problems, shot, get, until, look, onScreen, at, click, drag, eye, away, hold, vehicles, button, slide, load, empty, pause, close } = await play());
}, { timeout: 60000 });
after(() => close?.());

// ---- cameras

it('opens on a running city', async () => {
  assert.equal(await page.locator('#scene-name').textContent(), 'Rush Hour Intersection');
  assert.equal(await page.locator('#scene-list button[data-id^="osm_"]').count(), 3, 'real places');
  assert.equal(await page.locator('#scene-list button:not([data-id^="osm_"])').count(), 7, 'test tracks');
  assert.ok(await get('app.playback.out.count') > 10);
  assert.ok(Number(await page.locator('#k-fps').textContent()) > 5);
  assert.equal(await page.locator('#k-overlap').textContent(), '0');
  const before = await vehicles();
  await wait(700);
  const now = new Map((await vehicles()).map((v) => [v.id, v]));
  assert.ok(before.some((v) => now.has(v.id) && Math.hypot(now.get(v.id).x - v.x, now.get(v.id).y - v.y) > 1), 'something moves');
});

it('flies with the keys, looks with the right button', async () => {
  await look(0, -60, 40, 0, 0, 0);
  const a = await eye();
  await hold(['w'], 600);
  const b = await eye();
  const f = await get('(() => { const d = app.camera.position.clone(); app.camera.getWorldDirection(d); return d; })()');
  const step = { x: b.x - a.x, y: b.y - a.y, z: b.z - a.z }, l = Math.hypot(step.x, step.y, step.z);
  assert.ok(l > 4, `moved ${l}`);
  assert.ok((step.x * f.x + step.y * f.y + step.z * f.z) / l > 0.999, 'towards the aim');
  await wait(700);
  const c = await eye();
  await hold(['d'], 400); await wait(500);
  const d = await eye();
  assert.ok(d.x - c.x > 2 && Math.abs(d.y - c.y) < 0.01, 'D goes right, level');
  await hold(['Space'], 400); await wait(500);
  const e = await eye();
  assert.ok(e.y - d.y > 2, 'Space climbs');
  await hold(['c'], 300); await wait(500);
  assert.ok((await eye()).y < e.y - 1, 'C sinks');
  const s0 = await eye(); await hold(['a'], 500); await wait(600); const slow = away(await eye(), s0);
  const s1 = await eye(); await hold(['Shift', 'a'], 500); await wait(600); const fast = away(await eye(), s1);
  assert.ok(fast > 2.2 * slow, `turbo ${slow} -> ${fast}`);

  await page.mouse.move(720, 400);
  await page.mouse.wheel(0, -500);
  await until("parseFloat(document.querySelector('#cameras .note').textContent) > 20", 'the wheel raises the speed');
  for (let k = 0; k < 9; k++) await page.mouse.wheel(0, 3000);
  await until("document.querySelector('#cameras .note').textContent === '3.0 m/s'", 'the slowest speed');
  for (let k = 0; k < 9; k++) await page.mouse.wheel(0, -3000);
  await until("document.querySelector('#cameras .note').textContent === '80 m/s'", 'the fastest speed');

  const y0 = await eye();
  await page.mouse.move(700, 400); await page.mouse.down({ button: 'right' }); await page.mouse.move(900, 350, { steps: 5 }); await page.mouse.up({ button: 'right' });
  const y1 = await eye();
  assert.ok(y1.yaw < y0.yaw - 0.3 && y1.pitch > y0.pitch + 0.05, 'looks right and up');

  await look(0, -30, 3, 0, 0, 0);
  await hold(['c'], 900); await wait(300);
  assert.ok(Math.abs((await eye()).y - 1.5) < 0.2, 'stops at eye height');
  await get('app.rig.speed = 14');
});

it('keeps flying keys out of fields', async () => {
  await look(0, -60, 40, 0, 0, 0);
  const slider = page.locator('#conditions label.field', { hasText: 'Traffic Intensity' }).locator('input');
  await slider.focus();
  const a = await eye();
  await hold(['w'], 400);
  assert.ok(away(a, await eye()) < 1e-6, 'the camera stays while a slider has focus');
  await page.keyboard.press('ArrowRight');
  await until('app.status.settings.intensity === 55 && app.status.settings.demand > 1.05', 'the arrow key moves the slider');
  await page.keyboard.press('Escape');
  await hold(['w'], 400);
  assert.ok(away(a, await eye()) > 1, 'Escape gives the keys back');
  await slide('conditions', 'Traffic Intensity', 50);
  // Lose focus with a key down: nothing keeps moving.
  await page.keyboard.down('w'); await wait(100);
  await page.evaluate(() => window.dispatchEvent(new Event('blur')));
  await wait(700);
  const b = await eye(); await wait(300);
  assert.ok(away(b, await eye()) < 0.02, 'no stuck key');         // one would make 4 m
  await page.keyboard.up('w');
});

it('orbits, pans with the ground under the cursor and zooms to it', async () => {
  await look(0, -80, 70, 0, 0, 0);
  const a = await eye();
  await page.keyboard.press('Tab');
  await wait(700);
  const b = await eye();
  assert.equal(b.mode, 'orbit');
  assert.ok(away(a, b) < 1, `starts from the same view, moved ${away(a, b)}`);
  // Drag: the point first under the cursor is still there afterwards.
  const ground = (x, y) => page.evaluate(([px, py]) => { const p = app.tools.ground(app.tools.ray(app.hover.clone().set(px / innerWidth * 2 - 1, 1 - py / innerHeight * 2))); return p; }, [x, y]);
  await page.mouse.move(720, 420);
  const under = await ground(720, 420);
  await page.mouse.down(); await page.mouse.move(860, 470, { steps: 10 }); await wait(700);
  const now = await ground(860, 470);
  await page.mouse.up();
  assert.ok(Math.hypot(now.x - under.x, now.y - under.y) < 1, `the ground slipped ${Math.hypot(now.x - under.x, now.y - under.y).toFixed(1)} m under the cursor`);
  const p = await ground(500, 500);
  await page.mouse.move(500, 500);
  await page.mouse.wheel(0, -300); await wait(700);
  const q = await onScreen(p.x, p.y, p.z);
  assert.ok(Math.hypot(q.x - 500, q.y - 500) < 12, `zoom kept the point within ${Math.hypot(q.x - 500, q.y - 500).toFixed(0)} px`);
  assert.ok(await get('app.rig.orbit.dist') < 100);
  await page.mouse.move(700, 300); await page.mouse.down({ button: 'right' }); await page.mouse.move(700, 10, { steps: 6 }); await page.mouse.up({ button: 'right' }); await wait(600);
  assert.ok(Math.abs(await get('app.rig.orbit.pitch') - 15 * Math.PI / 180) < 0.02, 'pitch stops at 15 degrees');
  await page.keyboard.press('Tab');
  assert.equal((await eye()).mode, 'fly');
});

it('selects, chases and drives a vehicle, and flies off without a jump', async () => {
  await page.keyboard.press('Escape');
  await look(20, -34, 22, 0, 0, 0);
  // A vehicle well inside the picture.
  const pick = async () => {
    for (const v of await vehicles()) {
      const p = await onScreen(v.x, v.y, v.z + 0.8);
      if (v.cls > 0 && p.x > 250 && p.x < 1050 && p.y > 200 && p.y < 650) return v;
    }
  };
  const v = await pick();
  assert.ok(v, 'a vehicle in view');
  await pause(true); await wait(150);
  const now = (await vehicles()).find((x) => x.id === v.id);
  await click(now.x, now.y, now.z + 0.8);
  assert.ok(await get('app.selected?.vehicle'), 'something was picked');
  await until("document.querySelector('#card .big')?.textContent.includes('km/h')", 'the telemetry card');
  assert.ok(await get('app.ring.mesh.visible'), 'the ring');
  await shot('vehicle-card');
  await pause(false);
  await page.keyboard.press('f'); await wait(900);
  assert.equal((await eye()).mode, 'chase');
  const near = await get('(() => { const i = app.playback.find(app.selected.vehicle), f = app.playback.out.f, o = i * 12; return Math.hypot(app.camera.position.x - f[o], app.camera.position.z + f[o + 1]); })()');
  assert.ok(near < 25, `chasing from ${near} m`);
  await shot('chase');
  await page.keyboard.press('p'); await wait(900);
  assert.equal((await eye()).mode, 'pov');
  await shot('driver');
  await pause(true); await wait(300);
  const a = await eye();
  await page.keyboard.down('w'); await wait(50);
  const b = await eye();
  await page.keyboard.up('w');
  assert.equal(b.mode, 'fly');
  assert.ok(away(a, b) < 1.5, `jumped ${away(a, b).toFixed(2)} m`);
  await pause(false);
  await page.keyboard.press('Escape');
  assert.equal(await page.locator('#card').isVisible(), false);
});

it('glides to the bookmarks', async () => {
  for (const [name, z] of [['Overview', 85], ['Street', 2.2], ['Hero', 24]]) {
    await button('views', name).click(); await wait(750);
    assert.ok(Math.abs((await eye()).y - z) < 0.6, `${name} at ${z} m`);
  }
  const seen = new Set();
  for (let k = 0; k < 3; k++) { await page.keyboard.press('F1'); await wait(700); seen.add((await eye()).y.toFixed(0)); }
  assert.equal(seen.size, 3, 'F1 goes through all three');
});

it('locks the mouse on V and lets go on V', async () => {
  await page.mouse.click(720, 300);
  await page.keyboard.press('v');
  await until('document.pointerLockElement', 'pointer lock');
  await until("!document.getElementById('reticle').hidden", 'the reticle');  // the page hears of the lock a frame later
  assert.ok(await page.locator('#reticle').isVisible());
  const a = await eye();
  await page.mouse.move(820, 300, { steps: 4 });
  assert.notEqual((await eye()).yaw, a.yaw);
  await page.keyboard.press('v');
  await until('!document.pointerLockElement', 'the mouse back');
  await until("document.getElementById('reticle').hidden", 'no reticle');
});

// ---- time

it('pauses, steps one tick, changes speed, resets', async () => {
  await pause(true); await wait(200);
  const t0 = await get('app.playback.latest.time');
  await page.keyboard.press('.');
  await until(`app.playback.latest.time > ${t0}`, 'a step');
  await wait(150);
  assert.ok(Math.abs(await get('app.playback.latest.time') - t0 - 1 / 60) < 1e-6, 'exactly 1/60 s');
  await pause(false);
  for (const x of ['0.25x', '4x', '8x']) {
    await button('time', x).click();
    await until(`app.status.speed === ${parseFloat(x)}`, x);
  }
  const a = await get('app.playback.latest.time'); await wait(1500);
  assert.ok(await get('app.playback.latest.time') - a > 5, 'eight times is fast');
  await page.keyboard.press('['); await until('app.status.speed === 4', '[ slows down');
  await button('time', '1x').click(); await until('app.status.speed === 1', '1x');
  await page.keyboard.press('r');
  await until('app.playback.latest.time < 43', 'a fresh start', 8000);
});

// ---- tools

it('paints a spawn zone and tunes it', async () => {
  await load('sandbox');
  await empty();
  const road = await get('(() => { const r = app.map.streets.find((s) => s.e.len > 90 && s.e.lanes >= 2), a = r.at(25, 0), b = r.at(60, 0); return { id: r.e.id, a, b, half: r.half }; })()');
  const { a, b } = road, mid = { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 };
  await look(mid.x + 2, mid.y - 38, 45, mid.x, mid.y, 0);
  await page.keyboard.press('z');
  assert.equal(await button('tools', /^Spawn/).getAttribute('aria-pressed'), 'true');
  await drag([a.x, a.y, a.z], [b.x, b.y, b.z]);
  assert.ok(await get('!!app.ghosts.pad'), 'a preview while dragging');
  await shot('zone-ghost');
  await page.mouse.up();
  await until('app.selected?.zone && app.items.zones.size === 1', 'the zone and its card');
  const zone = () => get('[...app.items.zones.values()][0]?.zone');
  await slide('card', 'Vehicles per minute', 120);
  assert.equal((await zone()).rate, 120);
  for (const [name, c] of [['Motorbike swarm', 0], ['Rush hour cars', 1], ['Heavy freight', 4], ['Emergency wave', 5], ['Balanced', 1]]) {
    await button('card', name).click(); await wait(150);
    const { mix } = await zone();
    assert.equal(mix.indexOf(Math.max(...mix)), c, name);
    assert.equal(await button('card', name).getAttribute('aria-pressed'), 'true');
  }
  await slide('card', 'Buses', 100);
  assert.ok((await zone()).mix[3] > 0.3, 'a class slider changes the mix');
  await button('card', 'Balanced').click();
  await shot('zone-card');
  await button('card', 'Add 10 now').click();
  await until('app.playback.latest.count >= 6', 'the burst', 20000);
  await page.locator('#card label.check').click(); await wait(150);
  assert.equal((await zone()).active, false);
  await page.keyboard.press('Escape'); await page.keyboard.press('Escape');
  const pad = await get('(() => { const z = [...app.items.zones.values()][0].zone; return app.map.ribbons[z.edge].at((z.s0 + z.s1) / 2, z.d1 - 0.3); })()');
  await pause(true);
  await empty();
  await click(pad.x, pad.y, pad.z);
  assert.ok(await get('app.selected?.zone'), 'a click on the pad opens its card again');
  await button('card', 'Delete zone').click();
  await until('app.items.zones.size === 0', 'the zone gone');
  await page.keyboard.press('Control+z');
  await until('app.items.zones.size === 1', 'the zone back');
  await page.keyboard.press('Control+z');
  await until('app.items.zones.size === 0', 'and undone altogether');
  await page.keyboard.press('Control+y');
  await until('app.items.zones.size === 1', 'and redone');
  await page.keyboard.press('Control+z');
  await pause(false);
});

it('drops every kind of vehicle, and shows where it cannot', async () => {
  await slide('conditions', 'Traffic Intensity', 0);
  await pause(true);
  await empty();
  const r = await get('(() => { const r = app.map.streets.find((s) => s.e.len > 90 && s.e.lanes >= 2), w = r.e.width / r.e.lanes; return Array.from({ length: 7 }, (_, k) => r.at(10 + k * 12, -r.half + w / 2)); })()');
  await look(r[3].x + 2, r[3].y - 36, 55, r[3].x, r[3].y, 0);
  for (let c = 0; c < 7; c++) {
    await page.keyboard.press(String(c + 1));
    await at(r[c].x, r[c].y, r[c].z);
    await until(`app.ghosts.vehicles[${c}].visible && app.tools.fits === true`, `ghost of class ${c}`);
    if (c === 3) await shot('drop-ghost');
    await click(r[c].x, r[c].y, r[c].z);
    await until(`app.playback.latest.count === ${c + 1}`, `class ${c} on the road`);
  }
  assert.deepEqual((await vehicles()).map((v) => v.cls), [0, 1, 2, 3, 4, 5, 6]);
  await wait(200);
  await at(r[3].x + 0.5, r[3].y, r[3].z);
  await until('app.tools.fits === false', 'no room on top of the bus');
  const green = await get('app.ghosts.material.uniforms.uColor.value.g');
  assert.ok(green < 0.3, 'the ghost turns red');
  await shot('drop-refused');
  await click(r[3].x + 0.5, r[3].y, r[3].z);
  assert.equal(await get('app.playback.latest.count'), 7, 'and nothing is added');
  await page.keyboard.press('Escape');
});

it('breaks down, restarts, boosts and removes a vehicle', async () => {
  const car = (await vehicles()).find((v) => v.cls === 1);
  const flags = () => get(`app.playback.latest.flags[[...app.playback.latest.id].indexOf(${car.id})]`);
  await page.keyboard.press('t');
  await click(car.x, car.y, car.z + 0.7); await wait(150);
  assert.ok(await flags() & 32, 'broken down');
  await click(car.x, car.y, car.z + 0.7); await wait(150);
  assert.ok(!(await flags() & 32), 'running again');
  await page.keyboard.press('Escape');
  await click(car.x, car.y, car.z + 0.7);
  await until("[...document.querySelectorAll('#card button')].some((b) => b.textContent === 'Break down')", 'the card');
  await button('card', 'Break down').click();
  await until("[...document.querySelectorAll('#card button')].some((b) => b.textContent === 'Restart')", 'the other label');
  await button('card', 'Restart').click();
  await pause(false);
  await button('card', 'Boost').click();
  await until("[...document.querySelectorAll('#card button')].find((b) => b.textContent === 'Boost').getAttribute('aria-pressed') === 'true'", 'boosting');
  await button('card', 'Delete').click();
  await until(`![...app.playback.latest.id].includes(${car.id})`, 'the car gone');
  await until("document.getElementById('card').hidden", 'the card gone');
});

it('lays a row of cones and barriers, undoes and erases', async () => {
  await pause(true);
  await empty();
  const p = await get('(() => { const r = app.map.streets.find((s) => s.e.len > 90 && s.e.lanes >= 2); return [r.at(30, -1), r.at(54, 1), r.at(70, 0), r.at(76, 0)]; })()');
  await look(p[1].x + 2, p[1].y - 34, 38, p[1].x, p[1].y, 0);
  await page.keyboard.press('o');
  await drag([p[0].x, p[0].y, p[0].z], [p[1].x, p[1].y, p[1].z]);
  assert.ok(await get('app.ghosts.rows.cone.count') > 8, 'a row of ghosts');
  await shot('cone-ghosts');
  await page.mouse.up();
  await until('app.items.obstacles.length > 8', 'the cones');
  const n = await get('app.items.obstacles.length');
  await page.keyboard.press('i');
  await click(p[2].x, p[2].y, p[2].z);
  await until(`app.items.obstacles.length === ${n + 1}`, 'one barrier');
  await shot('cones-barrier');
  await page.keyboard.press('Control+z'); await until(`app.items.obstacles.length === ${n}`, 'the barrier undone');
  await page.keyboard.press('Control+z'); await until('app.items.obstacles.length === 0', 'the whole row undone at once');
  await button('tools', /^Redo/).click(); await until(`app.items.obstacles.length === ${n}`, 'the row redone');
  await button('tools', /Erase/).click();
  await click(p[0].x, p[0].y, p[0].z);
  await until(`app.items.obstacles.length === ${n - 1}`, 'one cone erased');
  await page.keyboard.press('Escape');
  await page.keyboard.press('r');
  await until('app.items.obstacles.length === 0', 'a reset clears them', 8000);
});

it('works the traffic lights', async () => {
  await load('rush_hour');
  await pause(false);
  const head = await get('(() => { const h = app.signals.heads.find((q) => q.at.y > 5); return { x: h.at.x, y: -h.at.z, z: h.at.y, signal: h.signal }; })()');
  await look(head.x * 0.2, head.y * 0.2, 9, head.x, head.y, head.z);
  const phase = await get(`app.status.signals[${head.signal}].phase`);
  await click(head.x, head.y, head.z);
  assert.equal(await get(`app.map.world.junctions[app.selected?.junction]?.signal`), head.signal, 'the light was picked');
  await until(`app.status.signals[${head.signal}].phase !== ${phase}`, 'the next phase', 12000);
  await shot('signal-card');
  await until(`app.status.signals[${head.signal}].lights.includes('G')`, 'a green', 12000);
  await button('card', 'Hold this phase').click();
  await until(`app.status.signals[${head.signal}].locked`, 'held');
  await button('card', 'Let it run').click();
  await until(`!app.status.signals[${head.signal}].locked`, 'running');
  await slide('card', 'Green, every phase', 30);
  await until(`app.status.signals[${head.signal}].greens.every((g) => g === 30)`, 'longer greens');
  await slide('card', 'Yellow', 5);
  await until(`app.status.signals[${head.signal}].yellow === 5`, 'longer yellow');
  await page.keyboard.press('Escape');
});

// ---- conditions and views

it('changes weather, light and temperament', async () => {
  await look(20, -34, 14, 0, 0, 0);
  for (const [name, key] of [['Sunset', 'sunset'], ['Night', 'night']]) {
    await button('conditions', name).click(); await wait(1700);
    assert.equal(await get('app.sky.time'), key);
    await shot(key);
  }
  assert.ok(await get('app.sky.night') > 0.95, 'lamps lit at night');
  await button('conditions', 'Rain').click();
  await until('app.status.settings.rain && app.sky.now.wet > 0.95 && app.sky.rainMesh.visible', 'rain');
  await shot('night-rain');
  await button('conditions', 'Day').click(); await wait(1700);
  await shot('day-rain');
  await button('conditions', 'Dry').click();
  await until('!app.status.settings.rain && !app.sky.rainMesh.visible', 'dry again');
  await slide('conditions', 'Aggressiveness', 1); await slide('conditions', 'Lane discipline', 0); await slide('conditions', 'Traffic Intensity', 80);
  const s = await get('app.status.settings');
  assert.deepEqual([s.aggressiveness, s.discipline, s.intensity, s.demand], [1, 0, 80, 1.8]);
  await page.locator('#conditions label.check').first().click();
  await until('app.status.settings.incidents', 'incident mode');
  await page.locator('#conditions label.check').first().click();
  await slide('conditions', 'Aggressiveness', 0.5); await slide('conditions', 'Lane discipline', 0.5); await slide('conditions', 'Traffic Intensity', 50);
});

it('shows the heatmap, the debugger and the key list', async () => {
  await look(40, -46, 40, 0, 0, 0);
  await page.keyboard.press('g'); await wait(900);
  assert.ok(await get('app.heatmap.mesh.visible'));
  await shot('heatmap');
  await page.keyboard.press('g');
  await page.keyboard.press('F3');
  await until('app.debug.on && app.debug.data && app.debug.paths.n > 100 && app.debug.boxes.n > 100', 'boxes and paths');
  await page.locator('#debug-card label.check', { hasText: 'Spatial hash' }).click();
  await until('app.debug.grid.n > 0', 'the hash grid');
  await shot('debugger');
  const all = await get('app.debug.paths.n');
  await button('debug-card', 'Selected').click();
  await until(`app.debug.paths.n < ${all} / 4`, 'only the selected vehicle');
  await button('debug-card', 'All vehicles').click();
  await button('debug-card', 'Test the alarm').click();
  await until('app.debug.beacon.visible', 'the beacon');
  assert.match(await page.locator('#debug-card .log li').first().textContent(), /^Test/);
  assert.equal(await page.locator('#k-overlap').textContent(), '0', 'a test does not count');
  await page.locator('#debug-card label.check', { hasText: 'Pause on overlap' }).click();
  await until('app.status.settings.pauseOnOverlap', 'pause on overlap');
  await page.keyboard.press('F3');
  await until('!app.debug.on', 'the debugger off');
  await page.keyboard.press('h');
  assert.ok(await page.locator('#help').isVisible());
  assert.ok((await page.locator('#help').textContent()).includes('Paint a spawn zone'));
  await shot('help');
  await page.keyboard.press('Escape');
  assert.equal(await page.locator('#help').isVisible(), false);
});

// ---- scenarios and window sizes

it('plays all seven scenarios', async () => {
  for (const id of ['highway', 'roundabout', 'boulevard', 'emergency', 't_junction', 'sandbox', 'rush_hour']) {
    await load(id);
    await wait(900);
    assert.ok(await get('app.playback.out.count') > 5, `${id} has traffic`);
    assert.equal(await get('app.status.stats.overlaps'), 0);
    await shot(`scene-${id}`);
  }
});

it('fits windows from a phone to a wide screen', async () => {
  for (const [width, height] of [[1920, 1080], [1280, 720], [1024, 700], [700, 900]]) {
    await page.setViewportSize({ width, height }); await wait(400);
    await shot(`size-${width}`);
    const boxes = await get(`['place', 'kpis', 'pin', 'views', 'radar', 'tools', 'conditions', 'time', 'cameras'].map((id) => { const r = document.getElementById(id).getBoundingClientRect(), side = document.getElementById('side').getBoundingClientRect(); return { id, l: r.left, t: r.top, r: r.right, b: id === 'conditions' ? Math.min(r.bottom, side.bottom) : r.bottom }; })`);
    for (const a of boxes) {
      assert.ok(a.l >= 0 && a.r <= width + 0.5 && a.t >= 0 && a.b <= height + 0.5, `${a.id} is off the ${width} px window`);
      for (const b of boxes) if (a.id < b.id) assert.ok(a.r <= b.l || b.r <= a.l || a.b <= b.t || b.b <= a.t, `${a.id} covers ${b.id} at ${width} px`);
    }
  }
  await page.setViewportSize({ width: 1440, height: 810 });
});

it('says so when the simulation goes away', async () => {
  server.stop();
  await until("document.getElementById('toasts').textContent.includes('has stopped')", 'a message');
});

it('printed no errors on the way', () => {
  assert.deepEqual(problems.filter((p) => !/WebSocket connection|ERR_CONNECTION/.test(p)), []);
});
