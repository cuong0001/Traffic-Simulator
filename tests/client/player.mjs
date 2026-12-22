// A player for the browser tests: the real server, a real Chrome, real mouse and
// key events. Needs Chrome and `npm install` in this folder; without them the
// tests say so and skip. PLAYWRIGHT=<url> points at playwright-core installed
// elsewhere; SHOTS=<folder> keeps pictures of what was seen.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import path from 'node:path';
import { exe, sleep as wait, start } from './program.mjs';

const { chromium } = await import(process.env.PLAYWRIGHT ?? 'playwright-core').catch(() => ({}));
export const skip = !exe ? 'build traffic_sandbox first' : !chromium ? 'run "npm install" in tests/client first' : false;
export const it = (name, body) => test(name, { skip, timeout: 90000 }, body);
export { wait };

// Starts the program with these arguments and opens its page. `prepare(page)` runs before the page loads.
export async function play(args = [], prepare = async () => {}) {
  const problems = [];
  const server = await start(...args);
  const browser = await chromium.launch({ channel: 'chrome', headless: true, args: ['--enable-gpu', '--ignore-gpu-blocklist', ...(process.platform === 'win32' ? ['--use-angle=d3d11'] : [])] });
  const page = await browser.newPage({ viewport: { width: 1440, height: 810 } });
  page.on('console', (m) => { if (['error', 'warning'].includes(m.type()) && !m.text().startsWith('overlap')) problems.push(m.text()); });
  page.on('pageerror', (e) => problems.push(String(e.stack)));
  await prepare(page);
  await page.goto(`http://127.0.0.1:${server.port}/`);

  const shot = (name) => process.env.SHOTS && page.screenshot({ path: path.join(process.env.SHOTS, `${name}.png`) });
  const get = (body, arg) => page.evaluate(`((arg) => { const app = window.app; return (${body}); })(${JSON.stringify(arg)})`);
  // Waits until the expression is true in the page.
  const until = (body, what, ms = 5000) => page.waitForFunction(`(() => { const app = window.app; try { return !!(${body}); } catch { return false; } })()`, null, { timeout: ms, polling: 40 }).catch(() => assert.fail(`waited in vain for: ${what}`));
  // Puts the camera at a place, in the simulation's axes: x east, y north, z up.
  const look = async (...v) => {
    await page.evaluate(([ex, ey, ez, tx, ty, tz]) => { const a = app.camera.position.clone().set(ex, ez, -ey); app.rig.goTo(a, a.clone().set(tx, tz, -ty), 0); }, v);
    await wait(80);
  };
  // Where a point of the street is on the screen.
  const onScreen = (x, y, z = 0) => page.evaluate(([px, py, pz]) => {
    const v = app.camera.position.clone().set(px, pz, -py).project(app.camera);
    return { x: (v.x + 1) / 2 * innerWidth, y: (1 - v.y) / 2 * innerHeight };
  }, [x, y, z]);
  const at = async (x, y, z) => { const p = await onScreen(x, y, z); await page.mouse.move(p.x, p.y, { steps: 3 }); await wait(60); return p; };
  const click = async (x, y, z) => { await at(x, y, z); await page.mouse.down(); await page.mouse.up(); await wait(120); };
  const drag = async (from, to, button = 'left') => {
    await at(...from);
    await page.mouse.down({ button });
    const p = await onScreen(...to);
    await page.mouse.move(p.x, p.y, { steps: 8 });
    await wait(80);
  };
  const eye = () => get('({ x: app.camera.position.x, y: app.camera.position.y, z: app.camera.position.z, yaw: app.rig.yaw, pitch: app.rig.pitch, mode: app.rig.mode })');
  const away = (a, b) => Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
  const hold = async (keys, ms) => { for (const k of keys) await page.keyboard.down(k); await wait(ms); for (const k of [...keys].reverse()) await page.keyboard.up(k); };
  const vehicles = () => get('Array.from({ length: app.playback.out.count }, (_, i) => { const f = app.playback.out.f, o = i * 12; return { id: app.playback.out.id[i], cls: app.playback.out.cls[i], x: f[o], y: f[o + 1], z: f[o + 2], yaw: f[o + 3], v: f[o + 6], flags: app.playback.out.flags[i] }; })');
  const button = (panel, name) => page.locator(`#${panel}`).getByRole('button', { name, exact: true });
  const slide = async (panel, label, value) => {
    const input = page.locator(`#${panel} label.field`, { hasText: label }).locator('input');
    await input.evaluate((el, v) => { el.focus(); el.value = v; el.dispatchEvent(new Event('input', { bubbles: true })); el.blur(); }, value);
    await wait(200);
  };
  const load = async (id) => {
    await page.click('#scene-button');
    await page.click(`#scene-list button[data-id="${id}"]`);
    await until(`app.world.id === '${id}' && document.getElementById('veil').classList.contains('gone')`, `scenario ${id}`, 20000);
    await wait(400);
  };
  // An empty, paused street to work on.
  const empty = async () => { await page.keyboard.press('Escape'); await page.keyboard.press('x'); await until('app.playback.latest.count === 0', 'no vehicles'); };
  const pause = async (on) => { if (await get('app.status.paused') !== on) await page.keyboard.press('k'); await until(`app.status.paused === ${on}`, `paused ${on}`); };

  const close = async () => { await browser.close(); server.stop(); };
  await until('app?.map && app.status && app.frames > 20', 'the first picture', 30000).catch(async (e) => { await close(); throw new Error(`${e.message}\n${problems.join('\n')}`); });
  return { page, server, problems, shot, get, until, look, onScreen, at, click, drag, eye, away, hold, vehicles, button, slide, load, empty, pause, close };
}
