// Cards for road surgery: a street, a junction, and a place that attracts traffic.
import { arrowOf, compass, h, press, put, segments, sentence, slider } from './dom.js';
import { FLOW } from '../render_3d/roadmap.js';
import { PLACES } from '../render_3d/items.js';

const heading = (r, back) => r.at(r.e.len * 0.5).yaw + (back ? Math.PI : 0);
export const nameOf = (e) => e.name || 'Unnamed street';

// Which lanes of a ribbon in use are open, lane 0 in the middle of the road.
export function openLanes(r, state, street) {
  const n = r.e.lanes, turned = r.e.reverses !== undefined, k = (r.e.reverses ?? r.e.id) === street ? 0 : 1;
  const kerb = state?.kerb[k] ?? 0, centre = state?.centre[k] ?? 0;
  return Array.from({ length: n }, (_, i) => { const built = turned ? n - 1 - i : i; return built >= centre && built < n - kerb; });
}

export function roadCard(hud, street) {
  const { app } = hud, { map, conn } = app, own = map.ribbons[street], twoWay = own.e.twin >= 0;
  const send = async (c, fields) => { const r = await conn.send(c, fields); if (r.ok) app.tools.did(1); else { app.toast(sentence(r.error)); paint(); } };
  const flow = segments(twoWay
    ? [['both', 'Both ways'], ['along', `One way ${arrowOf(heading(own))}`], ['against', `One way ${arrowOf(heading(own, true))}`], ['closed', 'Closed']]
    : [['both', `As built ${arrowOf(heading(own))}`], ['against', `Reversed ${arrowOf(heading(own, true))}`], ['closed', 'Closed']],
  (v) => send('road', { edge: street, flow: v }), 'Direction');
  flow.classList.add('wrap');
  const note = h('p', { className: 'sub' }), lanes = h('div', { className: 'lanes' });
  const speed = slider('Speed limit', { min: 20, max: 90, step: 5, show: (v) => `${v} km/h`, send: (v) => send('road', { edge: street, speed: v }), wait: 250 });
  const paint = () => {
    const state = map.changes?.get(street), mine = map.streets.filter((r) => map.streetOf(r.e.id) === street);
    flow.set(['both', twoWay ? 'along' : 'both', 'against', 'closed'][state?.flow ?? 0]);
    const emptying = map.ribbons.some((r) => !r.e.connector && map.streetOf(r.e.id) === street && r.e.flow === FLOW.emptying);
    put(note, emptying ? 'Nobody new turns in. The change is complete once the last vehicle has left.' : mine.every((r) => r.e.flow === FLOW.shut) ? 'Closed to all traffic.' : `${Math.round(own.e.len)} m, ${mine.map((r) => `${r.e.lanes} ${r.e.lanes > 1 ? 'lanes' : 'lane'} ${compass(heading(r))}`).join(', ')}`);
    lanes.replaceChildren(...mine.filter((r) => r.e.flow !== FLOW.shut).map((r) => {
      const open = openLanes(r, state, street), order = open.map((_, i) => i);
      if (r.side < 0) order.reverse();                       // as seen from behind the wheel, left to right
      return h('div', { className: 'lane-row' }, h('span', {}, `${arrowOf(heading(r))} ${compass(heading(r))}`), h('div', {}, order.map((i) => {
        const b = h('button', { className: 'lane', disabled: r.e.lanes < 2, title: r.e.lanes < 2 ? 'A single lane: close the road instead' : open[i] ? 'Close this lane' : 'Open this lane', onclick: () => send('lane', { edge: r.e.id, lane: i, open: !open[i] }) }, open[i] ? 'Open' : 'Closed');
        b.classList.toggle('shut', !open[i]);
        return b;
      })));
    }));
    speed.set(Math.min(90, Math.max(20, Math.round(own.e.speed * 3.6))));
  };
  paint();
  return { parts: [hud.title(nameOf(own.e)), note, flow, lanes, speed], roads: paint };
}

const TURN = { left: '↰ Left', right: '↱ Right', straight: '↑ Straight', merge: '↑ On', exit: '↱ Exit' };

export function junctionCard(hud, id) {
  const { app } = hud, { map, conn } = app, find = () => map.world.junctions[id];
  const tell = (r) => { if (!r.ok) app.toast(sentence(r.error)); return r; };
  const edit = async (fields) => { if (tell(await conn.send('junction', { id, ...fields })).ok) app.tools.did(1); else paint(); };
  const signal = (action, more = {}) => conn.send('signal', { id: find().signal, action, ...more }).then(tell);
  const control = segments([[false, 'Yield signs'], [true, 'Traffic lights']], (v) => edit({ lights: v }), 'Control');
  const hold = h('button', { onclick: () => signal(app.status.signals[find().signal].locked ? 'auto' : 'lock') }, 'Hold this phase');
  let green = 15, yellow = 3;
  const g = slider('Green, every phase', { min: 4, max: 60, step: 1, show: (v) => `${v} s`, send: (v) => signal('times', { green: v, yellow }), wait: 200 });
  const y = slider('Yellow', { min: 2, max: 8, step: 0.5, show: (v) => `${v} s`, send: (v) => signal('times', { green, yellow: v }), wait: 200 });
  const lights = h('div', {}, h('div', { className: 'row' }, h('button', { onclick: () => signal('next') }, 'Next phase'), hold), g, y);
  const arms = h('div', { className: 'arms' });
  let lamps = [];
  const paint = () => {
    const j = find(), on = j.signal >= 0;
    control.set(on);
    control.hidden = j.approaches.length < 2 && !on;
    lights.hidden = !on;
    lamps = [];
    arms.replaceChildren(...j.approaches.map((a) => map.ribbons[a]).filter((r) => r.e.flow !== FLOW.shut && r.e.links.length && map.streets.includes(r)).map((r) => {
      const from = compass(r.at(r.e.len).yaw + Math.PI), exits = new Map();
      for (const l of r.e.links) { const to = map.ribbons[l.to].e.to; if (!exits.has(to)) exits.set(to, { ...l, ribbon: map.ribbons[l.to] }); }
      const usable = [...exits.values()].filter((l) => map.ribbons[l.ribbon.e.to].e.flow !== FLOW.shut);
      const first = usable.find((l) => l.turn === 'straight') ?? usable[0];
      const state = on ? h('i', { className: 'lamp' }) : h('button', { className: 'rule', title: 'Who goes first here', onclick: () => edit({ yield: r.e.id, on: !r.e.yields }) }, r.e.yields ? 'Gives way' : 'Goes first');
      if (on && first) lamps.push([state, first.ribbon.e.group]);
      if (!on) press(state, !r.e.yields);
      return h('div', { className: 'arm' }, h('div', { className: 'arm-head' }, h('b', {}, `From the ${from}`), r.e.name ? h('span', { className: 'sub' }, r.e.name) : null, state),
        usable.length > 1 ? h('div', { className: 'turns' }, usable.map((l) => {
          const open = !map.bans.has(l.to), b = h('button', { title: open ? 'Forbid this turn' : 'Allow this turn', onclick: () => edit({ ban: l.to, on: open }) }, TURN[l.turn] ?? l.turn);
          b.classList.toggle('shut', !open);
          return b;
        })) : null);
    }));
    if (app.status) status(app.status);
  };
  const status = (s) => {
    const q = s.signals[find().signal];
    if (!q) return;
    for (const [lamp, group] of lamps) lamp.className = `lamp ${q.lights[group] ?? ''}`;
    green = Math.round(q.greens.reduce((a, b) => a + b, 0) / q.greens.length); yellow = q.yellow;
    g.set(green); y.set(yellow);
    put(hold, q.locked ? 'Let it run' : 'Hold this phase');
    press(hold, q.locked);
  };
  paint();
  const names = [...new Set(find().approaches.map((a) => map.world.edges[a].name).filter(Boolean))];
  return { parts: [hud.title(names.length > 1 ? names.slice(0, 2).join(' / ') : names[0] ? `Junction, ${names[0]}` : 'Junction'), control, lights, arms], roads: paint, status };
}

export function magnetCard(hud, id) {
  const { app } = hud, { conn } = app, find = () => app.items.magnets.get(id)?.magnet;
  const set = (fields) => conn.send('magnetSet', { id, ...fields }).then((r) => { if (!r.ok) app.toast(sentence(r.error)); });
  const label = h('input', { type: 'text', maxLength: 40, placeholder: 'Name', onchange: () => set({ label: label.value.trim() }), onkeydown: (e) => { if (e.key === 'Enter') label.blur(); } });
  label.setAttribute('aria-label', 'Name');
  const kind = segments(Object.entries(PLACES).map(([k, p]) => [k, p.name]), (k) => set({ kind: k }), 'Kind');
  kind.classList.add('wrap');
  const pull = slider('Pull weight', { min: 10, max: 90, step: 5, show: (v) => `${v}%`, send: (v) => set({ pull: v / 100 }) });
  const pause = slider('Drop-off pause', { min: 0, max: 10, step: 1, show: (v) => `${v} s`, send: (v) => set({ pause: v }) });
  const f = {}, facts = h('dl', { className: 'facts', style: 'margin-top:10px' }, [['arrivals', 'Arrived so far'], ['coming', 'On the way'], ['taken', 'Places taken'], ['full', 'Drove on, all full']].flatMap(([k, t]) => [h('dt', {}, t), f[k] = h('dd', {}, '0')]));
  const paint = () => {
    const m = find();
    if (!m) { app.select(null); return; }
    if (document.activeElement !== label) label.value = m.label;
    label.placeholder = PLACES[m.kind].name;
    kind.set(m.kind); pull.set(Math.round(m.pull * 100)); pause.set(m.pause);
  };
  const status = (s) => {
    const q = s.magnets?.find((x) => x.id === id), m = find();
    if (q && m) { put(f.arrivals, q.arrivals); put(f.coming, q.coming); put(f.taken, `${q.taken} of ${m.places}`); put(f.full, q.full); }
  };
  paint();
  if (app.status) status(app.status);
  return { parts: [hud.title('Destination'), label, kind, pull, pause, facts, h('div', { className: 'row' }, h('button', { className: 'danger', onclick: () => app.remove({ magnet: id }) }, 'Delete destination'))], items: paint, status };
}
