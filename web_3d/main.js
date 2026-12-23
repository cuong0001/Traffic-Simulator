// Puts it together: connection, scene, cameras, tools, panels, one render loop.
import * as THREE from './vendor/three/three.module.js';
import { Connection, F, Playback } from './render_3d/stream.js';
import { RoadMap } from './render_3d/roadmap.js';
import { City } from './render_3d/city.js';
import { Signals } from './render_3d/signals.js';
import { Fleet, uniforms as fleetUniforms } from './render_3d/vehicles.js';
import { glow } from './render_3d/props.js';
import { Sky } from './render_3d/sky.js';
import { Ghosts, Items, Ring } from './render_3d/items.js';
import { DebugView } from './render_3d/debug.js';
import { HeatMap } from './render_3d/heat.js';
import { Mirror } from './render_3d/mirror.js';
import { ground } from './render_3d/surfaces.js';
import { stitch } from './render_3d/satellite.js';
import { Overlays } from './render_3d/overlays.js';
import { MiniMap } from './player_ux/minimap.js';
import { Picker } from './player_ux/mappicker.js';
import { whyNotSpec } from './osm/spec.js';
import { Rig } from './player_ux/cameras.js';
import { sentence } from './player_ux/dom.js';
import { Input, isField } from './player_ux/input.js';
import { Tools } from './player_ux/tools.js';
import { Hud, SPEEDS } from './player_ux/hud.js';

const canvas = document.getElementById('view'), reticle = document.getElementById('reticle');
const FOV = 58;
export const GROUNDS = ['drawn', 'hybrid', 'photo'], BUILDINGS = ['solid', 'glass', 'hidden'];

class App {
  constructor() {
    const renderer = this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, stencil: true, powerPreference: 'high-performance' });
    renderer.toneMapping = THREE.NeutralToneMapping;
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFShadowMap;
    this.ratio = Math.min(devicePixelRatio, 2);
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(FOV, 1, 0.3, 3200);
    this.sky = new Sky(this.scene, renderer);
    this.fleet = new Fleet();
    this.ghosts = new Ghosts();
    this.mirror = new Mirror();
    this.ring = new Ring();
    this.debug = new DebugView([]);
    this.debugAll = true;
    this.scene.add(this.fleet.group, this.ghosts.group, this.ring.mesh, this.debug.group, this.debug.beacon);
    this.playback = new Playback();
    this.rig = new Rig(this.camera, (x, z) => this.height(x, z));
    this.tools = new Tools(this);
    this.hud = new Hud(this);
    this.radar = new MiniMap(this);
    this.hud.radar(true);
    this.picker = new Picker(this);
    this.input = new Input(window, (name, arg) => this.act(name, arg));
    this.ground = 'hybrid';
    this.buildings = 'solid';
    this.input.owner = (e) => this.picker.key(e);
    this.selected = null;
    this.status = null;
    this.classes = [];
    this.views = {};
    this.viewAt = -1;
    this.clock = 0;
    this.last = performance.now();
    this.fps = 60;
    this.slow = 0;
    this.pointer();
    this.dropping();
    addEventListener('resize', () => this.resize());
    this.resize();
    this.tools.set('select');
    this.hud.debugging(false);
    this.conn = new Connection(`ws://${location.host}/ws`, {
      snapshot: (s) => this.playback.push(s, performance.now() / 1000),
      message: (m) => this.message(m),
      open: () => { if (this.lostAt) this.toast('Connected again'); this.lostAt = 0; if (this.debug.on) this.askDebug(); },
      lost: () => { if (!this.lostAt) { this.lostAt = 1; if (this.map) this.toast('The simulation has stopped. Waiting for it to come back.', 'warn'); else this.hud.veil('Waiting for the simulation'); } },
    });
    requestAnimationFrame((t) => this.frame(t));
  }

  height(x, z) { return this.field ? this.field.sample(x, -z, this.field.z) * (this.field.sample(x, -z) < 6 ? 1 : 0) : 0; }
  toast(text, level, actions) { this.hud.toast(text, level, actions); }
  changed() { this.hud?.tool(this.tools); }
  cursor(c) { canvas.style.cursor = c; }

  // ---- from the simulation

  message(m) {
    if (m.t === 'hello') { this.classes = this.debug.classes = m.classes; this.hud.hello(m); }
    else if (m.t === 'world') this.build(m);
    else if (m.t === 'roads') this.roads(m);
    else if (m.t === 'items') {
      this.items?.set(m);
      this.hud.itemsChanged(m);
      if (this.items?.zones.has(this.newZone)) { this.select({ zone: this.newZone }); this.newZone = 0; }
      if (this.items?.magnets.has(this.newMagnet)) { this.select({ magnet: this.newMagnet }); this.newMagnet = 0; }
    }
    else if (m.t === 'status') {
      this.status = m;
      this.playback.paused = m.paused;
      this.playback.rate = m.paused ? 0 : Math.min(m.speed, Math.max(0.05, m.achieved * 1.02));
      this.sky.set(this.sky.time, m.settings.rain);
      this.hud.sky.set(this.sky.time);
      this.signals?.update(m.signals);
      this.hud.status(m);
    } else if (m.t === 'vehicle') {
      if (m.gone) { if (this.selected?.vehicle === m.id) { this.toast('That vehicle has left the scene'); this.select(null); } }
      else if (this.selected?.vehicle === m.id) { this.telemetry = m; this.hud.vehicle(m); }
    } else if (m.t === 'debug') { if (this.debug.on) this.debug.message(m); }
    else if (m.t === 'event') {
      this.toast(m.text, m.level);
      if (m.level === 'overlap') this.alarm(m);
    }
  }

  alarm(m, test) {
    const i = this.playback.find(m.a), f = this.playback.out.f;
    if (i >= 0) this.debug.flag({ x: f[i * F.n], y: f[i * F.n + 1] });
    const who = (m.state ?? []).map((v) => `${v.id} at ${Math.round(v.kmh)} km/h, edge ${v.edge}, s ${v.s.toFixed(1)}, d ${v.d.toFixed(2)}`).join('; ');
    this.hud.record(`${test ? 'Test: ' : ''}${m.time.toFixed(2)} s, ${m.a} and ${m.b}, ${(m.depth * 1000).toFixed(1)} mm. ${who}`, test);
    console.warn('overlap', m);
    clearTimeout(this.flagTimer);
    this.flagTimer = setTimeout(() => this.debug.flag(null), 8000);
  }
  testAlarm() {
    const { out } = this.playback;
    if (!out.count) return;
    const id = this.selected?.vehicle || out.id[0];
    this.alarm({ a: id, b: id, depth: 0, time: this.playback.time }, true);
  }

  // Restarting a place keeps its scene; roads that were changed come back in the message after this one.
  build(world) {
    const key = JSON.stringify([world.id, world.name, world.place?.lat, world.place?.lon, world.place?.radius, world.edges.length]), same = this.placeKey === key;
    this.placeKey = key;
    if (!same) this.world = world;
    this.playback.shots.length = 0;
    this.debug.flag(null);
    if (!same) {
      for (const o of [this.city, this.signals, this.overlays]) if (o) { this.scene.remove(o.group); o.dispose(); }
      if (this.items) this.scene.remove(this.items.group);
      if (this.heatmap) { this.scene.remove(this.heatmap.mesh); this.heatmap.mesh.geometry.dispose(); }
      const heat = this.heatmap?.mesh.visible;
      this.map = new RoadMap(world);
      this.city = new City(this.map);
      this.field = this.city.field;
      this.city.showBuildings(this.buildings);
      this.signals = new Signals(this.map);
      this.items = new Items(this.map);
      this.items.onBays = (bays) => this.city.clearBays(bays);
      this.overlays = new Overlays(this.map);
      this.scene.add(this.overlays.group);
      this.radar.set(this.map);
      this.fleet.ends = this.map.real ? this.map.ends : [];
      this.heatmap = new HeatMap(this.map);
      this.heatmap.mesh.visible = !!heat;
      this.scene.add(this.city.group, this.signals.group, this.items.group, this.heatmap.mesh);
      for (const [name, [x, y, z, tx, ty, tz]] of Object.entries(world.views)) this.views[name] = [new THREE.Vector3(x, z, -y), new THREE.Vector3(tx, tz, -ty)];
      this.drape(world.place);
      this.viewAt = 0;
      this.rig.goTo(...this.views.hero, 0);
      this.tools.set('select');
    }
    this.tools.batches.length = this.tools.undone.length = 0;
    this.select(null);
    this.hud.baseline.forget();
    this.hud.scene(world);
    if (same) this.hud.veil(null); else this.warm();
  }
  // Shaders are compiled side by side behind the curtain; one at a time, on first use, would
  // freeze the page for seconds. Those for puddles follow while the city is already there.
  async warm() {
    const { renderer, scene, camera } = this, turn = this.turn = (this.turn ?? 0) + 1, hidden = [];
    this.ready = false;
    scene.traverse((o) => { if (!o.visible) { hidden.push(o); o.visible = true; } });
    const job = renderer.compileAsync(scene, camera);
    renderer.setRenderTarget(this.mirror.target);
    const puddles = renderer.compileAsync(scene, camera);
    renderer.setRenderTarget(null);
    for (const o of hidden) o.visible = false;
    await job.catch(() => {});
    if (turn !== this.turn) return;
    this.ready = true;
    this.hud.veil(null);
    this.mirror.ready = false;
    await puddles.catch(() => {});
    this.mirror.ready = true;
  }
  roads(m) {
    if (!this.map.apply(m)) return;
    this.city.repaint();
    this.overlays.refresh();
    this.radar.stale = true;
    if (Signals.key(this.map) !== this.signals.key) {
      this.scene.remove(this.signals.group);
      this.signals.dispose();
      this.signals = new Signals(this.map);
      this.scene.add(this.signals.group);
      if (this.status) this.signals.update(this.status.signals);
    }
    this.hud.roadsChanged();
  }

  // ---- the ground of a real place

  // The aerial photo of a circle, fetched once and kept for the next visit in this session.
  photo(place, options) {
    const key = [place.lat, place.lon, place.radius].join();
    if (this.shot?.key !== key) {
      const job = stitch(place, options);
      this.shot = { key, job };
      job.then((p) => { if (!p) this.shot = null; }, () => { if (this.shot?.job === job) this.shot = null; });
    }
    return this.shot.job;
  }
  async drape(place) {
    ground.uPhoto.value?.dispose();
    ground.uPhoto.value = null;
    ground.uMode.value = 0;
    ground.uRim.value = place?.radius ?? 1e9;
    ground.uBox.value = this.city.plan?.half ?? 1;
    ground.uPlan.value = this.city.plan?.texture ?? null;
    this.credit = '';
    this.hud.ground(this);
    if (!place) return;
    const picture = await this.photo(place).catch(() => null);
    if (this.world.place !== place) return;
    if (!picture) { this.toast('No aerial photo here right now. The ground is drawn instead.', 'warn'); return; }
    const t = ground.uPhoto.value = new THREE.CanvasTexture(picture.canvas);
    t.colorSpace = THREE.SRGBColorSpace;
    t.anisotropy = Math.min(8, this.renderer.capabilities.getMaxAnisotropy());
    this.credit = picture.source.credit;
    this.setGround(this.ground);
  }
  setGround(mode) {
    this.ground = mode;
    ground.uMode.value = ground.uPhoto.value ? GROUNDS.indexOf(mode) : 0;
    this.hud.ground(this);
  }
  setBuildings(how) { this.buildings = how; this.city?.showBuildings(how); this.hud.houses(how); }
  // ---- places from the map, and files

  pick() { this.hud.scenes(false); this.picker.open(this.world?.place); }
  async saveFile() {
    const r = await this.conn.send('save');
    if (!r.ok) { this.toast(r.error); return; }
    const a = document.createElement('a'), url = URL.createObjectURL(new Blob([JSON.stringify(r.file)], { type: 'application/json' }));
    a.href = url;
    a.download = `${(r.file.name || this.world.name || 'map').normalize('NFKD').replace(/[^\w]+/g, '-').replace(/^-+|-+$/g, '').toLowerCase() || 'map'}.json`;
    a.click();
    setTimeout(() => URL.revokeObjectURL(url), 5000);
    this.toast(`Saved as ${a.download}`);
  }
  async openFile(file) {
    if (file.size > 20e6) { this.toast('This file is too large to be a saved map.', 'warn'); return; }
    let spec;
    try { spec = JSON.parse(await file.text()); } catch { this.toast('This is not a saved sandbox map.', 'warn'); return; }
    const no = spec?.base ? '' : whyNotSpec(spec);
    if (no) { this.toast(no, 'warn'); return; }
    if (await this.openSpec(spec)) this.toast(`Opened ${file.name}`);
  }
  // Hands a map to the simulation; its answer is a new world. False when it was refused.
  async openSpec(spec) {
    this.hud.veil('Building the city');
    const r = await this.conn.send('map', { spec });
    if (r.ok) {
      if (r.skipped) this.toast(`${r.skipped} saved ${r.skipped > 1 ? 'changes' : 'change'} no longer fit and were left out`, 'warn');
      for (const note of r.notes ?? []) this.toast(sentence(note));
      return true;
    }
    this.hud.veil(null);
    this.toast(r.error, 'warn');
    return false;
  }
  dropping() {
    const zone = document.getElementById('dropzone'), files = (e) => [...(e.dataTransfer?.types ?? [])].includes('Files');
    addEventListener('dragover', (e) => { if (files(e)) { e.preventDefault(); zone.hidden = false; } });
    addEventListener('dragleave', (e) => { if (!e.relatedTarget) zone.hidden = true; });
    addEventListener('drop', (e) => { if (!files(e)) return; e.preventDefault(); zone.hidden = true; if (e.dataTransfer.files[0]) this.openFile(e.dataTransfer.files[0]); });
  }
  async load(id) {
    if (id !== this.world?.id) this.hud.veil('Building the city');
    const r = await this.conn.send('scenario', { id });
    if (!r.ok) { this.hud.veil(null); this.toast(r.error); }
    return r.ok;
  }

  // ---- what the player can do

  act(name, arg) {
    const { conn, tools, rig } = this;
    switch (name) {
      case 'lock': if (document.pointerLockElement) document.exitPointerLock(); else canvas.requestPointerLock()?.catch?.(() => this.toast('Click the picture once, then press V')); break;
      case 'orbit': this.view(rig.mode === 'orbit' ? 'fly' : 'orbit'); break;
      case 'chase': case 'pov': this.view(rig.mode === name ? 'fly' : name); break;
      case 'bookmark': { const names = ['overview', 'street', 'hero']; this.bookmark(names[this.viewAt++ % 3]); break; }
      case 'drop': tools.set('drop', arg); break;
      case 'tool': tools.set(tools.id === arg ? 'select' : arg); break;
      case 'escape': if (document.pointerLockElement) document.exitPointerLock(); else if (this.hud.helpOpen) this.hud.help(false); else if (tools.id !== 'select') tools.set('select'); else this.select(null); break;
      case 'delete': this.remove(this.selected); break;
      case 'undo': tools.undo(); break;
      case 'redo': tools.redo(); break;
      case 'pause': conn.send('pause', { on: !this.status?.paused }); break;
      case 'step': conn.send('step'); break;
      case 'speed': { const i = SPEEDS.indexOf(this.status?.speed ?? 1); conn.send('speed', { x: SPEEDS[Math.min(SPEEDS.length - 1, Math.max(0, i + arg))] }); break; }
      case 'reset': conn.send('reset'); this.toast('Scenario restarted'); break;
      case 'clear': conn.send('clear'); break;
      case 'heat': { const on = !this.heatmap.mesh.visible; this.heatmap.mesh.visible = on; this.heatmap.next = 0; fleetUniforms.uHeat.value = on ? 1 : 0; this.hud.heat.setAttribute('aria-pressed', on); break; }
      case 'ground':
        if (!this.world?.place) this.toast('Photos of the ground belong to real places. Pick one on the map.');
        else if (!ground.uPhoto.value) this.toast('There is no aerial photo to show here');
        else this.setGround(GROUNDS[(GROUNDS.indexOf(this.ground) + 1) % 3]);
        break;
      case 'buildings': this.setBuildings(BUILDINGS[(BUILDINGS.indexOf(this.buildings) + 1) % 3]); break;
      case 'radar': this.radar.shown = !this.radar.shown; this.hud.radar(this.radar.shown); break;
      case 'debug': this.debug.on = !this.debug.on; this.hud.debugging(this.debug.on); this.hud.scope.set(this.debugAll); this.askDebug(); break;
      case 'help': this.hud.help(); break;
    }
  }
  askDebug() {
    this.hud.scope.set(this.debugAll);
    this.conn.send('debug', { on: this.debug.on, all: this.debugAll });
  }
  setTime(t) { this.sky.set(t, this.sky.rain); this.hud.sky.set(t); }

  view(mode) {
    if ((mode === 'chase' || mode === 'pov') && !this.selected?.vehicle) {
      // Nothing picked: take the vehicle nearest to the middle of the picture.
      const { out } = this.playback, v = new THREE.Vector3();
      let best = 0, close = 0.8;
      for (let i = 0; i < out.count; i++) {
        const o = i * F.n;
        v.set(out.f[o], out.f[o + 2] + 1, -out.f[o + 1]).project(this.camera);
        const d = Math.hypot(v.x, v.y) + v.z * 0.2;
        if (v.z < 1 && d < close) { close = d; best = out.id[i]; }
      }
      if (!best) { this.toast('Click a vehicle first'); return; }
      this.select({ vehicle: best });
    }
    this.rig.setMode(mode);
  }
  // To look at a place from as high and as steep as now.
  glideTo(x, y, seconds) {
    const { rig, camera } = this, z = this.height(x, -y);
    if (rig.mode === 'orbit') { rig.orbit.to.set(x, z, -y); return; }
    if (rig.mode !== 'fly') rig.setMode('fly');
    const pitch = Math.min(-0.3, rig.pitch), up = Math.max(12, camera.position.y - z), back = up / Math.tan(-pitch), to = new THREE.Vector3(x, z, -y);
    rig.goTo(new THREE.Vector3(x - Math.cos(rig.yaw) * back, z + up, -y + Math.sin(rig.yaw) * back), to, seconds);
  }
  bookmark(name) { if (this.views[name]) this.rig.goTo(...this.views[name]); }

  select(sel) {
    this.selected = sel;
    this.telemetry = null;
    this.hud.show(sel);
    this.outline();
    this.conn?.send('select', { id: sel?.vehicle ?? 0 });
    if (!sel?.vehicle && ['chase', 'pov'].includes(this.rig.mode)) this.rig.setMode('fly');
  }
  // The street or junction under the pointer, else the one whose card is open.
  outline(hit = null) {
    const s = hit ?? this.selected, o = this.overlays;
    if (!o) return;
    if (s?.road !== undefined) o.street(s.road);
    else o.junction(s?.junction ?? null);
  }
  openMagnet(id) { if (this.items.magnets.has(id)) this.select({ magnet: id }); else this.newMagnet = id; }
  // The reply to a painted zone comes before the zone itself does.
  openZone(id) { if (this.items.zones.has(id)) this.select({ zone: id }); else this.newZone = id; }
  async remove(sel) {
    if (sel?.vehicle) this.conn.send('remove', { id: sel.vehicle });
    if (sel?.zone && (await this.conn.send('removeZone', { id: sel.zone })).ok) { this.tools.did(1); this.select(null); }
    if (sel?.magnet && (await this.conn.send('removeMagnet', { id: sel.magnet })).ok) { this.tools.did(1); this.select(null); }
  }

  // ---- mouse

  pointer() {
    let button = -1, moved = 0, last = null;
    const ndc = (e) => document.pointerLockElement ? new THREE.Vector2(0, 0) : new THREE.Vector2((e.clientX / innerWidth) * 2 - 1, 1 - (e.clientY / innerHeight) * 2);
    canvas.addEventListener('contextmenu', (e) => e.preventDefault());
    canvas.addEventListener('pointerdown', (e) => {
      if (isField(document.activeElement)) document.activeElement.blur();
      if (e.button === 1) { e.preventDefault(); if (this.rig.mode !== 'orbit') { this.act('lock'); return; } }
      button = e.button; moved = 0; last = [e.clientX, e.clientY];
      if (!document.pointerLockElement) canvas.setPointerCapture(e.pointerId);
      if (button === 0) this.tools.down(ndc(e));
    });
    canvas.addEventListener('pointermove', (e) => {
      const dx = document.pointerLockElement ? e.movementX : last ? e.clientX - last[0] : 0, dy = document.pointerLockElement ? e.movementY : last ? e.clientY - last[1] : 0;
      const was = this.hover;
      last = [e.clientX, e.clientY];
      this.hover = ndc(e);
      if (document.pointerLockElement) { this.rig.look(dx, dy); return; }
      if (button >= 0) moved += Math.abs(dx) + Math.abs(dy);
      if (button === 2) this.rig.look(dx, dy);
      else if (this.rig.mode === 'orbit' && (button === 1 || (button === 0 && this.tools.id === 'select'))) { if (moved > 4 && was) this.rig.pan(was, this.hover); }
    });
    const release = (e) => {
      const was = button, still = moved <= 4;
      button = -1;
      if (e.type === 'pointercancel') { this.tools.drag = null; return; }
      if (was === 0 && (still || this.tools.drag)) this.tools.up(ndc(e));
      if (was === 2 && still && this.tools.id !== 'select') this.tools.set('select');
    };
    canvas.addEventListener('pointerup', release);
    canvas.addEventListener('pointercancel', release);
    canvas.addEventListener('pointerleave', () => { this.hover = null; if (button < 0) this.ghosts.clear(); });
    canvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      const steps = -Math.sign(e.deltaY) * Math.min(3, Math.abs(e.deltaY) / (e.deltaMode ? 3 : 100));
      this.rig.wheel(steps, ndc(e));
    }, { passive: false });
    document.addEventListener('pointerlockchange', () => { reticle.hidden = !document.pointerLockElement; button = -1; this.hover = document.pointerLockElement ? new THREE.Vector2(0, 0) : null; });
  }

  // ---- drawing

  resize() {
    this.renderer.setPixelRatio(this.ratio);
    this.renderer.setSize(innerWidth, innerHeight, false);
    this.camera.aspect = innerWidth / innerHeight;
    this.camera.updateProjectionMatrix();
  }
  // Fewer pixels when the computer cannot keep up, before anything else is given up.
  adapt(dt) {
    this.slow = this.fps < 38 && !document.hidden && !this.picker.shown ? this.slow + dt : 0;
    if (this.slow < 2.5 || this.ratio <= 0.6) return;
    this.slow = 0;
    this.ratio = Math.max(0.6, this.ratio * 0.78);
    this.resize();
  }

  frame(t) {
    requestAnimationFrame((n) => this.frame(n));
    const dt = Math.min(0.1, Math.max(0.0005, (t - this.last) / 1000));
    this.fps += (1 / dt - this.fps) * Math.min(1, dt * 2.5);
    this.last = t;
    if (!this.map || !this.ready) return;
    this.adapt(dt);
    this.clock += dt;
    const { rig, playback, sky } = this, before = playback.time;
    const cars = playback.advance(performance.now() / 1000, dt), simDt = Math.min(1, Math.max(0, playback.time - before));

    const held = this.input.held;
    if (held.size && !this.hud.flown) { this.hud.flown = true; this.hud.hint(); }
    let ride = null, at = -1;
    if (this.selected?.vehicle && (at = playback.find(this.selected.vehicle)) >= 0) {
      const o = at * F.n, f = cars.f, k = this.classes[cars.cls[at]];
      ride = { x: f[o], y: f[o + 1], z: f[o + 2], yaw: f[o + F.yaw], pitch: f[o + F.pitch], roll: f[o + F.roll], cls: cars.cls[at], length: k.length, height: k.height };
    }
    if (!rig.update(dt, held, ride)) this.toast('That vehicle has left the scene');
    const above = this.camera.position.y - this.height(this.camera.position.x, this.camera.position.z);
    const near = Math.min(3, Math.max(0.12, above * 0.05)), fov = rig.mode === 'pov' ? 72 : FOV;
    if (Math.abs(this.camera.near / near - 1) > 0.15 || Math.abs(this.camera.fov - fov) > 0.05) {
      this.camera.near = near;
      this.camera.fov += (fov - this.camera.fov) * Math.min(1, dt * 9);
      this.camera.updateProjectionMatrix();
    }

    fleetUniforms.uClock.value = glow.uClock.value = ground.uClock.value = this.clock;
    const { at: focus, reach } = rig.focus();
    sky.update(dt, this.clock, this.camera, focus, reach);
    this.fleet.update(cars, simDt, this.camera.position, { night: sky.night, rain: sky.rain, hide: rig.mode === 'pov' && !rig.tween ? this.selected?.vehicle : 0 });
    this.city.update(playback.time, this.status?.crosswalks);
    this.items.update(this.clock, this.selected?.zone, this.selected?.magnet);
    this.overlays.update(this.clock);
    this.overlays.rescue(this.status?.missions ?? [], (id) => { const k = playback.find(id) * F.n; return k >= 0 ? { x: cars.f[k], y: cars.f[k + 1], z: cars.f[k + 2] } : null; }, this.clock);
    this.ring.show(ride && rig.mode !== 'pov' ? ride : null, ride ? ride.length * 0.62 + 0.9 : 1, this.clock);
    this.heatmap.update(cars, this.clock);
    this.debug.update(cars);
    this.radar.update(cars, this.clock);
    if (this.hover) this.tools.move(this.hover);
    this.ghosts.update(this.clock);
    if (sky.now.wet > 0.05 && above < 160 && this.mirror.ready) this.mirror.render(this.renderer, this.scene, this.camera, this.height(focus.x, focus.z), [sky.rainMesh, this.ghosts.group, this.ring.mesh, this.debug.group, this.heatmap.mesh, this.overlays.group, this.fleet.pools]);
    else this.mirror.off();
    if (!this.picker.shown) this.renderer.render(this.scene, this.camera);
    this.frames = (this.frames ?? 0) + 1;
    if (this.frames % 6 === 0) this.hud.frame(this.fps, rig);
  }
}

try {
  window.app = new App();             // reachable from the console and from the browser tests
} catch (e) {
  console.error(e);
  document.getElementById('veil-text').textContent = 'This browser cannot open a WebGL 2 view. Turn on hardware acceleration, or try Chrome, Edge or Firefox.';
}
