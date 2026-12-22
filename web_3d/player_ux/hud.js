// The panels round the picture. Values come in through update(); everything the
// player does goes out through `app`.
import { KEYS } from './input.js';
import { TOOLS } from './tools.js';
import { $, check, h, icon, press, put, segments, sentence, slider } from './dom.js';
import { Baseline } from './baseline.js';
import { Missions } from './missions.js';
import { junctionCard, magnetCard, roadCard } from './roadcard.js';
import { STATES } from '../render_3d/stream.js';
import { CLASSES } from '../render_3d/vehicles.js';

export const SPEEDS = [0.25, 0.5, 1, 2, 4, 8];
const PRESETS = [['balanced', 'Balanced'], ['rush', 'Rush hour cars'], ['motorbikes', 'Motorbike swarm'], ['freight', 'Heavy freight'], ['emergency', 'Emergency wave']];
const NAMES = ['Motorbikes', 'Cars', 'Vans', 'Buses', 'Trucks', 'Ambulances', 'Police'];

// Traffic intensity in words, and who is on the road.
const CROWD = [[0, 'Empty'], [25, 'Quiet'], [50, 'Normal'], [80, 'Rush Hour'], [100, 'Chaos']];
export const crowd = (v) => CROWD.reduce((a, b) => (Math.abs(b[0] - v) < Math.abs(a[0] - v) ? b : a))[1];
const REGIONS = [['motorbikes', 'Mixed Asian'], ['urban', 'Balanced Urban'], ['commute', 'Car Commute'], ['freight', 'Heavy Freight']];

export class Hud {
  constructor(app) {
    this.app = app;
    this.card = null;
    this.folded = false;
    this.baseline = new Baseline(app);
    this.missions = new Missions(app);
    this.buildFiles();
    this.buildTools();
    this.buildViews();
    this.buildTime();
    this.buildCameras();
    this.buildConditions();
    this.buildDebug();
    this.buildHelp();
    new ResizeObserver(() => document.documentElement.style.setProperty('--foot', `${$('bottom').offsetHeight}px`)).observe($('bottom'));
    $('scene-button').onclick = () => this.scenes($('scene-list').hidden);
    addEventListener('pointerdown', (e) => { if (!$('scene').contains(e.target)) this.scenes(false); });
    // After a click the keyboard belongs to the camera again; a key press keeps focus where it was.
    document.addEventListener('pointerup', () => setTimeout(() => { const a = document.activeElement; if (a?.tagName === 'BUTTON') a.blur(); }));
  }

  // ---- fixed panels

  hello(m) {
    const group = (title, list) => [h('h3', {}, title), ...list.map((s) => h('button', { role: 'menuitemradio', 'data-id': s.id, onclick: () => { this.scenes(false); this.app.load(s.id); } }, h('b', {}, s.name), h('span', {}, s.blurb)))];
    $('scene-list').replaceChildren(...group('Real places', m.places ?? []), ...group('Test tracks', m.scenarios));
    this.places = m.places ?? [];
    this.presets = m.presets;
  }
  scenes(open) { $('scene-list').hidden = !open; $('scene-button').setAttribute('aria-expanded', open); }
  scene(world) {
    put($('scene-name'), world.name);
    for (const b of $('scene-list').querySelectorAll('button')) b.setAttribute('aria-checked', b.dataset.id === world.id);
    this.show(null);
  }

  buildFiles() {
    const { app } = this;
    $('pick-button').append(icon('globe'), 'Pick Real-World Map');
    $('pick-button').onclick = () => app.pick();
    this.file = h('input', { type: 'file', accept: '.json,application/json', hidden: true, onchange: () => { if (this.file.files[0]) app.openFile(this.file.files[0]); this.file.value = ''; } });
    $('files').append(h('button', { title: 'Keep this place, with everything you changed, as one file', onclick: () => app.saveFile() }, icon('save'), 'Save'), h('button', { title: 'Open a saved map. You can also drop the file on the page.', onclick: () => this.file.click() }, icon('load'), 'Load Saved Map'), this.file);
    for (const b of $('files').querySelectorAll('button')) b.setAttribute('aria-label', b.textContent);
  }
  buildTools() {
    const { app } = this;
    this.tools = TOOLS.map((t) => { const b = h('button', { title: t.hint, onclick: () => app.tools.set(t.id) }, icon(t.icon ?? t.id), h('span', {}, t.name), h('kbd', {}, t.key)); b.id_ = t.id; return b; });
    this.undo = h('button', { title: 'Take back the last change', onclick: () => app.act('undo') }, icon('undo'), h('span', {}, 'Undo'), h('kbd', {}, '^Z'));
    this.redo = h('button', { title: 'Do it again', onclick: () => app.act('redo') }, icon('redo'), h('span', {}, 'Redo'), h('kbd', {}, '^Y'));
    $('tools').append(...this.tools, h('i', { className: 'cut' }), this.undo, this.redo);
    this.classes = CLASSES.map((name, i) => h('button', { onclick: () => app.tools.set('drop', i) }, name, h('kbd', {}, i + 1)));
    this.kinds = [['ambulance', 'Ambulance'], ['police', 'Police']].map(([k, name]) => { const b = h('button', { onclick: () => { app.tools.kind = k; this.tool(app.tools); } }, name); b.k = k; return b; });
  }
  tool(tools) {
    for (const b of this.tools) press(b, b.id_ === tools.id);
    this.classes.forEach((b, i) => press(b, i === tools.cls));
    this.kinds.forEach((b) => press(b, b.k === tools.kind));
    const list = tools.id === 'drop' ? this.classes : tools.id === 'rescue' ? this.kinds : null;
    if (list && $('choices').firstChild !== list[0]) $('choices').replaceChildren(...list);
    $('choices').hidden = !list;
    this.hint();
  }

  // What is shown: ground, buildings, heat map, mini-map, debugger, and the ready-made views.
  buildViews() {
    const { app } = this, make = (name, text, key, title, action) => h('button', { title: `${title}  ( ${key} )`, onclick: () => app.act(action) }, icon(name), h('span', {}, text), h('kbd', {}, key));
    this.groundButton = make('ground', 'Ground', 'M', 'Drawn ground, photo with asphalt, or photo only', 'ground');
    this.houseButton = make('buildings', 'Solid', 'B', 'Buildings solid, see-through or hidden', 'buildings');
    this.heat = make('heat', 'Heatmap', 'G', 'Colour by speed', 'heat');
    this.radarButton = make('radar', 'Map', 'N', 'Mini-map', 'radar');
    this.debug = make('debug', 'Debugger', 'F3', 'Physics debugger', 'debug');
    $('views').append(this.groundButton, this.houseButton, this.heat, this.radarButton, this.debug, make('keys', 'Keys', 'H', 'Every key', 'help'), h('i', { className: 'cut' }),
      ...['overview', 'street', 'hero'].map((v) => h('button', { className: 'plain', title: 'Fly to this view', onclick: () => app.bookmark(v) }, v[0].toUpperCase() + v.slice(1))));
  }
  ground(app) {
    const real = !!app.world?.place;
    this.groundButton.disabled = !real;
    put(this.groundButton.children[1], real && app.credit ? { drawn: 'Stylized', hybrid: 'Hybrid', photo: 'Satellite' }[app.ground] : real ? 'Stylized' : 'Ground');
    put($('credit'), real ? `Map data ${app.world.place.credit}${app.credit && app.ground !== 'drawn' ? `. ${app.credit.replace(`, ${app.world.place.credit}`, '')}` : ''}` : '');
  }
  houses(how) { put(this.houseButton.children[1], { solid: 'Solid', glass: 'See-through', hidden: 'Hidden' }[how]); press(this.houseButton, how !== 'solid'); }
  radar(on) { press(this.radarButton, on); }
  hint() {
    const { tools, rig } = this.app;
    const t = tools.id !== 'select' ? tools.hint ?? TOOLS.find((x) => x.id === tools.id).hint
      : rig.mode === 'orbit' ? 'Orbit: right drag turns, left drag moves, the wheel zooms to the cursor.'
        : rig.mode === 'chase' || rig.mode === 'pov' ? 'Press W, A, S or D to fly off from here.'
          : this.flown ? '' : 'Fly with W A S D, right drag to look, Space and C for up and down. H lists every key.';
    put($('hint'), t);
  }

  buildTime() {
    const { app } = this;
    this.pause = h('button', { id: 'pause', title: '( K )', onclick: () => app.act('pause') });
    this.speed = segments(SPEEDS.map((s) => [s, `${s}x`]), (s) => app.conn.send('speed', { x: s }), 'Speed of time');
    $('time').append(this.pause, h('button', { title: 'One tick of 1/60 s  ( . )', onclick: () => app.act('step') }, 'Step'), this.speed, h('i', { className: 'cut' }),
      h('button', { title: 'Start the scenario again  ( R )', onclick: () => app.act('reset') }, 'Reset'),
      h('button', { title: 'Remove all vehicles  ( X )', onclick: () => app.act('clear') }, 'Clear'));
  }

  buildCameras() {
    const { app } = this;
    this.mode = segments([['fly', 'Fly'], ['orbit', 'Orbit'], ['chase', 'Chase'], ['pov', 'Driver']], (m) => app.view(m), 'Camera');
    this.fly = h('span', { className: 'note', title: 'Wheel changes the fly speed' });
    $('cameras').append(this.fly, this.mode);
  }

  buildConditions() {
    const { app } = this, set = (key) => (value) => app.conn.send('set', { key, value });
    const pct = (v) => `${Math.round(v * 100)}%`;
    this.sky = segments([['day', 'Day'], ['sunset', 'Sunset'], ['night', 'Night']], (t) => app.setTime(t), 'Time of day');
    this.rain = segments([[false, 'Dry'], [true, 'Rain']], set('rain'), 'Weather');
    this.rain.style.marginTop = '5px';
    this.intensity = slider('Traffic Intensity', { min: 0, max: 100, step: 5, show: (v) => `${v}% ${crowd(v)}`, send: set('intensity') });
    this.intensity.classList.add('main');
    this.region = segments(REGIONS, (v) => app.conn.send('set', { key: 'region', value: v }).then((r) => app.toast(r.ok ? 'New arrivals follow the new mix' : sentence(r.error))), 'Traffic mix');
    this.region.classList.add('wrap');
    this.aggro = slider('Aggressiveness', { min: 0, max: 1, step: 0.05, show: pct, send: set('aggressiveness') });
    this.lanes = slider('Lane discipline', { min: 0, max: 1, step: 0.05, show: pct, send: set('discipline') });
    this.crashes = check('Hard impacts leave wrecks', set('incidents'));
    this.smoke = check('Breakdowns smoke', (v) => { app.fleet.showSmoke = v; });
    this.smoke.set(true);
    const body = h('div', {}, this.intensity, h('p', { className: 'sub', style: 'margin:9px 0 4px' }, 'Traffic mix'), this.region, h('p', { className: 'sub', style: 'margin:11px 0 4px' }, 'Time and weather'), this.sky, this.rain, this.aggro, this.lanes, this.crashes, this.smoke);
    const fold = h('button', { onclick: () => { body.hidden = !body.hidden; put(fold, body.hidden ? 'Show' : 'Hide'); } }, 'Hide');
    $('conditions').append(h('div', { className: 'head' }, h('h2', {}, 'Traffic'), fold), body);
  }

  buildHelp() {
    const groups = new Map();
    for (const k of KEYS) if (k.group) groups.set(k.group, [...(groups.get(k.group) ?? []), k]);
    $('help').append(h('div', { className: 'head' }, h('h2', {}, 'Keys'), h('button', { onclick: () => this.help(false) }, 'Close')),
      h('div', { className: 'cols' }, [...groups].map(([g, list]) => h('section', {}, h('h3', {}, g), h('dl', {}, list.flatMap((k) => [h('dt', {}, k.keys), h('dd', {}, k.text)]))))));
  }
  help(on = $('help').hidden) { $('help').hidden = !on; }
  get helpOpen() { return !$('help').hidden; }

  buildDebug() {
    const { app } = this, { debug } = app;
    const part = (key, label) => { const c = check(label, (v) => { debug.show[key] = v; app.askDebug(); }); c.set(debug.show[key]); return c; };
    this.scope = segments([[true, 'All vehicles'], [false, 'Selected']], (all) => { app.debugAll = all; app.askDebug(); }, 'Show paths for');
    this.halt = check('Pause on overlap', (v) => app.conn.send('set', { key: 'pauseOnOverlap', value: v }));
    this.watch = {};
    const facts = h('dl', { className: 'facts' }, [['overlaps', 'Overlaps found'], ['interventions', 'Hard stops by the safety net'], ['assists', 'Deadlocks helped'], ['stuck', 'Stuck now']].flatMap(([k, t]) => [h('dt', {}, t), this.watch[k] = h('dd', {}, '0')]));
    this.log = h('ol', { className: 'log' });
    $('debug-card').append(h('div', { className: 'head' }, h('h2', {}, 'Debugger'), h('button', { onclick: () => app.act('debug') }, 'Close')), facts, h('div', { style: 'height:9px' }), this.scope,
      part('boxes', 'Collision boxes'), part('paths', 'Paths, threats and conflict points'), part('vectors', 'Speed and sideways arrows'), part('grid', 'Spatial hash cells'), this.halt,
      h('div', { className: 'row' }, h('button', { title: 'Marks a vehicle as if the watchdog had caught it', onclick: () => app.testAlarm() }, 'Test the alarm')), this.log);
  }
  debugging(on) { $('debug-card').hidden = !on; press(this.debug, on); }
  record(text, test) {
    this.log.prepend(h('li', {}, text));
    while (this.log.children.length > 30) this.log.lastChild.remove();
    if (!test) $('k-overlap-box').classList.add('alarm');
  }

  // ---- the card for whatever is selected

  show(sel) {
    this.sel = sel;
    this.card = null;
    const box = $('card');
    box.hidden = !sel;
    if (!sel) return;
    this.card = sel.vehicle ? this.vehicleCard(sel.vehicle) : sel.zone ? this.zoneCard(sel.zone) : sel.magnet ? magnetCard(this, sel.magnet) : sel.road !== undefined ? roadCard(this, sel.road) : junctionCard(this, sel.junction);
    box.replaceChildren(...this.card.parts);
  }
  title(text) { return h('div', { className: 'head' }, text instanceof Node ? text : h('h2', {}, text), h('button', { onclick: () => this.app.select(null) }, 'Close')); }

  vehicleCard(id) {
    const { app } = this, f = {}, name = h('h2', {}, 'Vehicle'), big = h('p', { className: 'big' });
    const facts = h('dl', { className: 'facts' }, [['state', 'Doing'], ['accel', 'Acceleration'], ['threat', 'Watching'], ['gap', 'Distance to it'], ['ttc', 'Time to collision'], ['limit', 'Speed limit'], ['street', 'Street']].flatMap(([k, t]) => [h('dt', {}, t), f[k] = h('dd')]));
    const stall = h('button', { onclick: () => app.conn.send('stall', { id }) }, 'Break down');
    const boost = h('button', { onclick: () => app.conn.send('boost', { id }) }, 'Boost');
    const chase = h('button', { onclick: () => app.view('chase') }, 'Chase'), pov = h('button', { onclick: () => app.view('pov') }, 'Driver');
    return {
      parts: [this.title(name), big, facts, h('div', { className: 'row' }, chase, pov, stall, boost, h('button', { className: 'danger', onclick: () => app.conn.send('remove', { id }) }, 'Delete'))],
      vehicle: (m) => {
        put(name, `${CLASSES[m.cls]} ${m.id}`);
        big.replaceChildren(String(Math.round(m.kmh)), ' ', h('small', {}, 'km/h'));
        put(f.state, m.inJunction && m.state < 3 ? 'Crossing a junction' : STATES[m.state]);
        put(f.accel, `${m.accel >= 0 ? '+' : ''}${m.accel.toFixed(1)} m/s²`);
        put(f.threat, m.threat ? sentence(m.threat.kind) + (m.threat.kind === 'vehicle' ? ` ${m.threat.id}` : '') : 'Clear road');
        put(f.gap, m.threat ? `${m.threat.gap.toFixed(1)} m` : '');
        put(f.ttc, m.threat?.ttc != null ? `${m.threat.ttc.toFixed(1)} s` : 'None');
        put(f.limit, `${Math.round(m.limit)} km/h`);
        put(f.street, m.visiting ? 'Going to a destination' : m.street || 'No name');
        put(stall, m.crashed ? 'Tow away' : m.stalled ? 'Restart' : 'Break down');
        press(boost, m.boost > 0);
      },
      mode: (mode) => { press(chase, mode === 'chase'); press(pov, mode === 'pov'); },
    };
  }

  zoneCard(id) {
    const { app } = this, find = () => app.items.zones.get(id)?.zone, set = (fields) => app.conn.send('zoneSet', { id, ...fields }).then((r) => { if (!r.ok) app.toast(sentence(r.error)); });
    const rate = slider('Vehicles per minute', { min: 0, max: 240, step: 5, show: String, send: (v) => set({ rate: v }) });
    const mix = NAMES.map((n, c) => slider(n, {
      min: 0, max: 100, step: 5, show: (v) => `${v}%`,
      send: (v) => { const m = find().mix.map((x) => x * 100); m[c] = v; if (m.some((x) => x > 0)) set({ mix: m.map((x) => x / 100) }); else app.toast('At least one type has to stay'); },
    }));
    const presets = PRESETS.map(([k, t]) => { const b = h('button', { onclick: () => set({ mix: k }) }, t); b.k = k; return b; });
    const active = check('Active', (v) => set({ active: v }));
    const paint = () => {
      const z = find();
      if (!z) { app.select(null); return; }
      rate.set(z.rate);
      active.set(z.active);
      const all = z.mix.reduce((a, b) => a + b, 0);
      mix.forEach((m, c) => m.set(Math.round((z.mix[c] ?? 0) / all * 20) * 5));
      presets.forEach((b) => press(b, this.presets[b.k].every((w, c) => Math.abs(w - (z.mix[c] ?? 0)) < 1e-6)));
    };
    paint();
    return {
      parts: [this.title('Spawn zone'), rate, h('div', { className: 'row' }, presets), h('div', { className: 'mix', style: 'margin-top:6px' }, mix), active,
        h('div', { className: 'row' }, h('button', { onclick: () => app.conn.send('zoneBurst', { id, n: 10 }) }, 'Add 10 now'), h('button', { className: 'danger', onclick: () => app.remove({ zone: id }) }, 'Delete zone'))],
      items: paint,
    };
  }

  // ---- live values

  status(s) {
    put($('k-count'), s.stats.vehicles);
    if (s.kpi) this.baseline.update(s.kpi);
    this.missions.update(s.missions);
    put($('k-physics'), s.physics.toFixed(2));
    put($('k-overlap'), s.stats.overlaps);
    $('k-overlap-box').classList.toggle('alarm', s.stats.overlaps > 0);
    put(this.pause, s.paused ? 'Play' : 'Pause');
    press(this.pause, s.paused);
    this.speed.set(s.speed);
    const slow = !s.paused && s.achieved < s.speed * 0.8;
    $('time').title = slow ? `This computer manages ${s.achieved.toFixed(1)}x` : '';
    this.rain.set(s.settings.rain);
    this.intensity.set(Math.round(s.settings.intensity));
    this.region.set(s.settings.region);
    this.aggro.set(s.settings.aggressiveness);
    this.lanes.set(s.settings.discipline);
    this.crashes.set(s.settings.incidents);
    this.halt.set(s.settings.pauseOnOverlap);
    if (!$('debug-card').hidden) {
      for (const k of ['overlaps', 'interventions', 'assists']) put(this.watch[k], s.stats[k]);
      const list = s.stats.stuck.join();
      if (this.stuck !== list) {
        this.stuck = list;
        this.watch.stuck.replaceChildren(s.stats.stuck.length ? h('div', { className: 'links' }, s.stats.stuck.slice(0, 12).map((id) => h('button', { onclick: () => { this.app.select({ vehicle: id }); this.app.view('chase'); } }, id))) : 'None');
      }
    }
    this.card?.status?.(s);
  }
  vehicle(m) { this.card?.vehicle?.(m); }
  roadsChanged() { this.card?.roads?.(); }
  itemsChanged(m) { this.undo.disabled = !m.undo; this.redo.disabled = !m.redo; this.card?.items?.(); }
  frame(fps, rig) {
    put($('k-fps'), Math.round(fps));
    put(this.fly, rig.mode === 'fly' ? `${rig.speed.toFixed(rig.speed < 10 ? 1 : 0)} m/s` : '');
    this.fly.hidden = rig.mode !== 'fly';
    if (this.shown !== rig.mode) { this.shown = rig.mode; this.mode.set(rig.mode); this.card?.mode?.(rig.mode); this.hint(); }
    else this.card?.mode?.(rig.mode);
  }
  veil(text) { $('veil').classList.toggle('gone', !text); if (text) put($('veil-text'), text); }
  toast(text, level = '', actions = []) {
    const p = h('p', { className: level }, text, actions.map(([name, go]) => h('button', { onclick: () => { p.remove(); go(); } }, name))), box = $('toasts');
    if (box.lastChild?.textContent === text) box.lastChild.remove();
    box.append(p);
    while (box.children.length > 3) box.firstChild.remove();
    setTimeout(() => p.remove(), actions.length ? 9000 : level ? 6000 : 3000);
  }
}
