// Pick any place on Earth: a street map to move around on, a circle to draw, and
// the steps from there to a running city.
import { $, h, icon, press, put, segments, slider } from './dom.js';
import { TILE, latOfTile, lonOfTile, metresPerPixel, tileX, tileY } from '../osm/geo.js';
import { MapError, download } from '../osm/overpass.js';
import { CREDIT, toSpec } from '../osm/spec.js';
import { recall, remember } from '../osm/store.js';

export const RADIUS = { min: 150, max: 600, usual: 350, large: 500 };
const LAYERS = {
  street: { url: (z, x, y) => `https://tile.openstreetmap.org/${z}/${x}/${y}.png`, credit: CREDIT, max: 19 },
  photo: { url: (z, x, y) => `https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/${z}/${y}/${x}`, credit: 'Imagery © Esri, Maxar, Earthstar Geographics', max: 19 },
};
const DRAW_FROM = 13;                              // zoom from which a circle is large enough to draw
const STEPS = ['Fetching OSM geometry...', 'Cleaning road graph & portals...', 'Stitching satellite imagery...', 'Building 3D city...'];
const SEARCH = 'https://nominatim.openstreetmap.org/search';

export const readout = (radius) => `Radius: ${Math.round(radius)}m • Area: ${(Math.PI * radius * radius / 1e6).toFixed(2)} km²`;
export const clampRadius = (r) => Math.min(RADIUS.max, Math.max(RADIUS.min, Math.round(r / 10) * 10));

// "10.77, 106.68" typed into the search box.
export function parsePoint(text) {
  const m = /^\s*(-?\d+(?:\.\d+)?)\s*[,;\s]\s*(-?\d+(?:\.\d+)?)\s*$/.exec(text);
  return m && Math.abs(m[1]) <= 85 && Math.abs(m[2]) <= 180 ? { lat: +m[1], lon: +m[2] } : null;
}

// What to call a place nobody searched for: its most important named street.
const ORDER = ['motorway', 'trunk', 'primary', 'secondary', 'tertiary', 'unclassified', 'residential', 'living_street'];
export function nameFor(spec) {
  const size = new Map();
  for (const w of spec.ways) if (w.name) size.set(w.name, (size.get(w.name) ?? 0) + (w.pts.length / 2) * 4 ** (ORDER.length - ORDER.indexOf(w.kind)));
  return [...size].sort((a, b) => b[1] - a[1])[0]?.[0] ?? `${spec.lat.toFixed(4)}, ${spec.lon.toFixed(4)}`;
}

export class Picker {
  constructor(app) {
    this.app = app;
    this.view = { lat: 20, lon: 40, zoom: 2.6 };
    this.circle = null;                            // {lat, lon, radius}
    this.layer = 'street';
    this.mode = 'draw';
    this.tiles = new Map();
    this.shown = false;
    this.failed = 0;
  }

  // ---- panel

  make() {
    const box = $('picker');
    this.canvas = h('canvas', { tabIndex: 0 });
    this.canvas.setAttribute('aria-label', 'World map. Arrow keys move it, plus and minus zoom, Enter puts the circle in the middle.');
    this.query = h('input', { type: 'search', placeholder: 'Search a city, street or place, or type 10.77, 106.68', autocomplete: 'off' });
    this.query.setAttribute('aria-label', 'Search a place');
    this.found = h('div', { className: 'found' });
    const form = h('form', { onsubmit: (e) => { e.preventDefault(); this.search(this.query.value.trim()); } }, this.query, h('button', { type: 'submit' }, 'Search'));
    this.layers = segments([['street', 'Map'], ['photo', 'Satellite']], (v) => { this.layer = v; this.layers.set(v); this.failed = 0; this.draw(); }, 'Map style');
    this.layers.set('street');
    this.modes = segments([['draw', 'Draw circle'], ['move', 'Move map']], (v) => { this.mode = v; this.modes.set(v); this.tell(); }, 'What dragging does');
    this.modes.set('draw');
    this.size = slider('Radius', { min: RADIUS.min, max: RADIUS.max, step: 10, show: (v) => `${v} m`, send: () => {} });
    this.size.input.addEventListener('input', () => { this.radius = +this.size.input.value; if (this.circle) this.circle.radius = this.radius; this.changed(); });
    this.size.set(this.radius = RADIUS.usual);
    this.text = h('p', { id: 'pick-readout' });
    this.badge = h('p', { className: 'badge', hidden: true }, 'Large area: takes longer to build and may run slower');
    this.go = h('button', { id: 'pick-build', disabled: true, onclick: () => this.build() }, 'Build this place');
    this.ready = h('div', { className: 'presets' });
    this.tip = h('p', { className: 'tip' });
    this.credit = h('p', { className: 'credit' });
    this.away = h('p', { className: 'away', hidden: true }, 'The map cannot be reached. The ready-made places below work without the internet.');
    this.job = h('div', { className: 'job', hidden: true });
    box.append(this.canvas, h('div', { className: 'pick-top' }, h('div', { className: 'panel search' }, form, this.found), h('div', { className: 'panel tools' }, this.modes, this.layers, h('button', { onclick: () => this.close() }, 'Close'))),
      h('div', { className: 'notes' }, this.tip, this.away),
      h('div', { className: 'pick-bottom' }, h('div', { className: 'panel ready' }, h('h2', {}, 'Ready to go'), this.ready), h('div', { className: 'panel choice' }, this.text, this.size, this.badge, this.go)), this.credit, this.job);
    this.pointer();
    new ResizeObserver(() => this.draw()).observe(this.canvas);
  }

  open(place) {
    if (!this.canvas) this.make();
    this.ready.replaceChildren(...this.app.hud.places.map((p) => h('button', { 'data-id': p.id, onclick: () => this.preset(p) }, h('b', {}, p.name), h('span', {}, p.blurb))));
    if (place && !this.circle) { this.circle = { lat: place.lat, lon: place.lon, radius: clampRadius(place.radius) }; this.radius = this.circle.radius; this.size.set(this.radius); this.view = { lat: place.lat, lon: place.lon, zoom: 15.6 }; }
    this.shown = true;
    this.failed = 0;
    $('picker').hidden = false;
    this.job.hidden = true;
    this.changed();
    this.canvas.focus({ preventScroll: true });
  }
  close() { this.stop?.abort(); this.shown = false; $('picker').hidden = true; }
  // While this is open the keys belong to it. True: the key has been dealt with.
  key(e) {
    if (!this.shown) return false;
    if (e.code === 'Escape') { e.preventDefault(); if (!this.job.hidden) this.cancel(); else this.close(); return true; }
    if (document.activeElement !== this.canvas) return true;
    const { width, height } = this.canvas.getBoundingClientRect(), step = { ArrowLeft: [-0.2, 0], ArrowRight: [0.2, 0], ArrowUp: [0, -0.2], ArrowDown: [0, 0.2] }[e.code];
    if (step) this.pan(-step[0] * width, -step[1] * height);
    else if (e.key === '+' || e.key === '=') this.zoom(0.5, width / 2, height / 2);
    else if (e.key === '-') this.zoom(-0.5, width / 2, height / 2);
    else if (e.code === 'Enter') { if (this.view.zoom < DRAW_FROM) this.view.zoom = 15.5; this.put(this.view.lat, this.view.lon); }
    else return true;
    e.preventDefault();
    return true;
  }

  put(lat, lon, radius = this.radius) {
    this.radius = clampRadius(radius);
    this.circle = { lat: +lat.toFixed(5), lon: +(((lon + 540) % 360) - 180).toFixed(5), radius: this.radius };
    this.size.set(this.radius);
    this.changed();
  }
  changed() {
    put(this.text, this.circle ? readout(this.circle.radius) : 'No circle yet');
    this.badge.hidden = !(this.circle?.radius > RADIUS.large);
    this.go.disabled = !this.circle;
    this.tell();
    this.draw();
  }
  tell() {
    const near = this.view.zoom >= DRAW_FROM;
    put(this.tip, !near ? 'Search for a place, or zoom in with the wheel' : this.mode === 'move' ? 'Drag to move the map. Click to put the circle there' : this.circle ? 'Drag the middle to move the circle, its edge to resize it. Right drag moves the map' : 'Press where the middle should be and drag outwards. Right drag moves the map');
  }

  // ---- the map

  // Page coordinates of a point, and back.
  toPage(lat, lon) {
    const { width, height } = this.canvas.getBoundingClientRect(), k = TILE * 2 ** this.view.zoom / 1;
    let dx = tileX(lon, 0) - tileX(this.view.lon, 0);
    dx -= Math.round(dx);
    return [width / 2 + dx * k, height / 2 + (tileY(lat, 0) - tileY(this.view.lat, 0)) * k];
  }
  toEarth(px, py) {
    const { width, height } = this.canvas.getBoundingClientRect(), k = TILE * 2 ** this.view.zoom;
    return { lat: latOfTile(tileY(this.view.lat, 0) + (py - height / 2) / k, 0), lon: lonOfTile(tileX(this.view.lon, 0) + (px - width / 2) / k, 0) };
  }
  pan(dx, dy) {
    const { width, height } = this.canvas.getBoundingClientRect(), p = this.toEarth(width / 2 - dx, height / 2 - dy);
    this.view.lat = Math.min(85, Math.max(-85, p.lat));
    this.view.lon = ((p.lon + 540) % 360) - 180;
    this.draw();
  }
  zoom(steps, px, py) {
    const at = this.toEarth(px, py);
    this.view.zoom = Math.min(19, Math.max(2, this.view.zoom + steps));
    const now = this.toPage(at.lat, at.lon);
    this.pan(px - now[0], py - now[1]);
    this.tell();
  }

  pointer() {
    const { canvas } = this, at = (e) => { const b = canvas.getBoundingClientRect(); return [e.clientX - b.left, e.clientY - b.top]; };
    let drag = null, from = null, moved = 0;
    const metres = (a, b, lat) => Math.hypot(a[0] - b[0], a[1] - b[1]) * metresPerPixel(lat, this.view.zoom);
    // What is under the pointer: the middle of the circle, its edge, or the map.
    const part = (p) => {
      if (!this.circle || this.view.zoom < DRAW_FROM) return 'map';
      const c = this.toPage(this.circle.lat, this.circle.lon), r = this.circle.radius / metresPerPixel(this.circle.lat, this.view.zoom), d = Math.hypot(p[0] - c[0], p[1] - c[1]);
      return d < 16 ? 'middle' : Math.abs(d - r) < 9 ? 'edge' : 'map';
    };
    canvas.addEventListener('contextmenu', (e) => e.preventDefault());
    canvas.addEventListener('pointerdown', (e) => {
      canvas.setPointerCapture(e.pointerId);
      from = at(e); moved = 0;
      const what = part(from);
      drag = e.button !== 0 ? 'pan' : what !== 'map' ? what : this.mode === 'draw' && this.view.zoom >= DRAW_FROM ? 'new' : 'pan';
      if (e.button) moved = 99;
    });
    canvas.addEventListener('pointermove', (e) => {
      const p = at(e);
      if (!drag) { canvas.style.cursor = { middle: 'move', edge: 'ew-resize', map: this.mode === 'draw' && this.view.zoom >= DRAW_FROM ? 'crosshair' : 'grab' }[part(p)]; return; }
      moved += Math.abs(p[0] - from[0]) + Math.abs(p[1] - from[1]);
      if (drag === 'pan') { this.pan(p[0] - from[0], p[1] - from[1]); from = p; return; }
      if (moved < 5) return;
      if (drag === 'new') { const c = this.toEarth(...from); this.put(c.lat, c.lon, metres(from, p, c.lat)); }
      else if (drag === 'middle') { const q = this.toEarth(...p); this.put(q.lat, q.lon); }
      else if (drag === 'edge') this.put(this.circle.lat, this.circle.lon, metres(this.toPage(this.circle.lat, this.circle.lon), p, this.circle.lat));
    });
    const end = (e) => {
      if (drag && moved < 5 && e.type === 'pointerup' && drag !== 'middle' && drag !== 'edge') {
        const p = this.toEarth(...at(e));
        if (this.view.zoom < DRAW_FROM) { this.zoom(3, ...at(e)); } else this.put(p.lat, p.lon);
      }
      drag = null;
    };
    canvas.addEventListener('pointerup', end);
    canvas.addEventListener('pointercancel', end);
    canvas.addEventListener('wheel', (e) => { e.preventDefault(); this.zoom(-Math.sign(e.deltaY) * Math.min(1, Math.abs(e.deltaY) / (e.deltaMode ? 3 : 100)) * 0.5, ...at(e)); }, { passive: false });
  }

  tile(z, x, y) {
    const key = `${this.layer}/${z}/${x}/${y}`;
    let t = this.tiles.get(key);
    if (!t) {
      t = new Image();
      t.onload = () => { this.failed = 0; this.away.hidden = true; this.draw(); };
      t.onerror = () => { t.bad = true; if (++this.failed > 5) this.away.hidden = false; };
      t.src = LAYERS[this.layer].url(z, x, y);
    } else this.tiles.delete(key);
    this.tiles.set(key, t);                          // the most recent ones are last
    if (this.tiles.size > 500) this.tiles.delete(this.tiles.keys().next().value);
    return t;
  }
  draw() {
    if (!this.shown || this.waiting) return;
    this.waiting = true;
    requestAnimationFrame(() => { this.waiting = false; this.paint(); });
  }
  paint() {
    const { canvas, view } = this, { width, height } = canvas.getBoundingClientRect(), ratio = Math.min(2, devicePixelRatio), g = canvas.getContext('2d');
    if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) { canvas.width = Math.round(width * ratio); canvas.height = Math.round(height * ratio); }
    g.setTransform(ratio, 0, 0, ratio, 0, 0);
    g.fillStyle = '#20262b';
    g.fillRect(0, 0, width, height);
    const layer = LAYERS[this.layer], z = Math.min(layer.max, Math.max(1, Math.round(view.zoom + (ratio > 1.4 ? 0.6 : 0)))), n = 2 ** z, size = TILE * 2 ** (view.zoom - z);
    const cx = tileX(view.lon, z), cy = tileY(view.lat, z), x0 = Math.floor(cx - width / 2 / size), x1 = Math.floor(cx + width / 2 / size), y0 = Math.max(0, Math.floor(cy - height / 2 / size)), y1 = Math.min(n - 1, Math.floor(cy + height / 2 / size));
    const usable = (t) => t?.complete && !t.bad && t.naturalWidth;
    for (let y = y0; y <= y1; y++) for (let x = x0; x <= x1; x++) {
      const w = ((x % n) + n) % n, left = width / 2 + (x - cx) * size, top = height / 2 + (y - cy) * size, t = this.tile(z, w, y);
      if (usable(t)) { g.drawImage(t, left, top, size + 0.6, size + 0.6); continue; }
      // Until it is here: the same ground from a coarser tile already loaded.
      for (let up = 1; up < 6 && z - up > 0; up++) {
        const p = this.tiles.get(`${this.layer}/${z - up}/${w >> up}/${y >> up}`), part = TILE / 2 ** up;
        if (usable(p)) { g.drawImage(p, (w % 2 ** up) * part, (y % 2 ** up) * part, part, part, left, top, size + 0.6, size + 0.6); break; }
      }
    }
    put(this.credit, layer.credit);
    if (!this.circle) return;
    const c = this.circle, [px, py] = this.toPage(c.lat, c.lon), r = c.radius / metresPerPixel(c.lat, view.zoom);
    if (r < 5) { g.fillStyle = '#ffc02e'; g.strokeStyle = '#1b1503'; g.lineWidth = 2; g.beginPath(); g.arc(px, py, 7, 0, 7); g.fill(); g.stroke(); return; }
    g.fillStyle = 'rgba(12,14,16,.42)';
    g.beginPath(); g.rect(0, 0, width, height); g.moveTo(px + r, py); g.arc(px, py, r, 0, 2 * Math.PI); g.fill('evenodd');
    g.strokeStyle = c.radius > RADIUS.large ? '#ff8a2a' : '#ffc02e'; g.lineWidth = 3;
    g.beginPath(); g.arc(px, py, r, 0, 7); g.stroke();
    g.fillStyle = '#ffc02e'; g.strokeStyle = '#1b1503'; g.lineWidth = 2;
    for (const [x, y, s] of [[px, py, 8], [px + r, py, 6], [px - r, py, 6], [px, py + r, 6], [px, py - r, 6]]) { g.beginPath(); g.arc(x, y, s, 0, 7); g.fill(); g.stroke(); }
  }

  // ---- search

  async search(text) {
    if (!text) return;
    const point = parsePoint(text);
    if (point) { this.found.replaceChildren(); this.named = null; this.view = { ...point, zoom: 15.6 }; this.put(point.lat, point.lon); return; }
    // The search service is run by volunteers and allows one question a second.
    const wait = (this.asked ?? 0) + 1100 - Date.now(), turn = this.turn = (this.turn ?? 0) + 1;
    this.found.replaceChildren(h('p', {}, 'Searching...'));
    if (wait > 0) await new Promise((r) => setTimeout(r, wait));
    if (turn !== this.turn) return;
    this.asked = Date.now();
    let list;
    try {
      const r = await fetch(`${SEARCH}?${new URLSearchParams({ q: text, format: 'jsonv2', limit: '6' })}`);
      if (!r.ok) throw new Error(String(r.status));
      list = await r.json();
    } catch {
      if (turn === this.turn) this.found.replaceChildren(h('p', {}, 'The search service cannot be reached right now. Try again in a moment, or type coordinates.'));
      return;
    }
    if (turn !== this.turn) return;
    this.found.replaceChildren(...(list.length ? list.map((p) => {
      const [first, ...rest] = p.display_name.split(', ');
      return h('button', { onclick: () => { this.found.replaceChildren(); this.named = { name: first, lat: +p.lat, lon: +p.lon }; this.view = { lat: +p.lat, lon: +p.lon, zoom: 15.6 }; this.put(+p.lat, +p.lon); } }, h('b', {}, first), h('span', {}, rest.join(', ')));
    }) : [h('p', {}, `Nothing found for "${text}"`)]));
  }

  // ---- from the circle to the city

  async preset(p) {
    this.view = { lat: p.lat, lon: p.lon, zoom: 15.6 };
    this.put(p.lat, p.lon, p.radius);
    if (await this.app.load(p.id)) this.close();
  }

  progress(at, detail = '') {
    this.at = at;
    this.rows.forEach((r, i) => { r.className = i < at ? 'done' : i === at ? 'now' : ''; put(r.lastChild, i === at ? detail : ''); });
  }
  cancel() { this.stop?.abort(); this.job.hidden = true; }
  fail(text) {
    this.job.firstChild.replaceChildren(h('h2', {}, 'This place could not be built'), h('p', {}, text), h('div', { className: 'row' }, h('button', { id: 'pick-again', onclick: () => this.build() }, 'Try again'), h('button', { onclick: () => { this.job.hidden = true; } }, 'Back to the map')));
  }

  async build() {
    if (!this.circle) return;
    const { app } = this, place = { ...this.circle }, stop = this.stop = new AbortController(), { signal } = stop;
    this.rows = STEPS.map((s) => h('li', {}, h('b', {}, s), h('span', {})));
    this.job.replaceChildren(h('div', { className: 'panel' }, h('h2', {}, readout(place.radius)), h('ol', {}, this.rows), h('button', { id: 'pick-cancel', onclick: () => this.cancel() }, 'Cancel')));
    this.job.hidden = false;
    this.progress(0);
    const alive = () => { if (signal.aborted) throw new DOMException('cancelled', 'AbortError'); };
    try {
      let spec = await recall(place), tiles = '';
      // The photo is on its way while the roads are.
      const photo = app.photo(spec ?? place, { signal, onTile: (n, all) => { tiles = `${n} of ${all} tiles`; if (this.at === 2) this.progress(2, tiles); } }).catch(() => null);
      if (spec) this.progress(0, 'Kept from your last visit');
      else {
        const osm = await download(place, { signal, onStep: (s) => this.progress(0, s) });
        spec = toSpec(osm, place);
        const near = this.named && Math.hypot(this.named.lat - place.lat, (this.named.lon - place.lon) * Math.cos(place.lat * Math.PI / 180)) < 0.006;
        spec.name = near ? this.named.name : nameFor(spec);
      }
      alive();
      this.progress(1, `${spec.ways.length} mapped roads, ${spec.buildings.length} buildings`);
      const seen = await app.conn.send('map', { spec, check: true });
      if (!seen.ok) throw new MapError(seen.error);
      remember(place, spec);
      alive();
      this.progress(2, tiles);
      await photo;
      alive();
      this.progress(3, `${seen.streets} streets, ${seen.junctions} junctions`);
      await new Promise((r) => setTimeout(r, 60));          // let the last step show before the page is busy
      const r = await app.conn.send('map', { spec });
      if (!r.ok) throw new MapError(r.error);
      this.stop = null;
      this.close();
    } catch (e) {
      if (signal.aborted) return;
      this.fail(e instanceof MapError || e.message ? e.message : String(e));
    }
  }
}
