// Rescue vehicles under way: how long they have been driving and how far it still is.
import { $, h, put } from './dom.js';
import { CLASSES } from '../render_3d/vehicles.js';

export const clock = (s) => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
export const metres = (m) => (m >= 1000 ? `${(m / 1000).toFixed(1)} km` : `${Math.round(m / 10) * 10} m`);

export class Missions {
  constructor(app) { this.app = app; this.tiles = new Map(); }

  update(list) {
    const { app } = this, seen = new Set();
    for (const m of list ?? []) {
      seen.add(m.id);
      let t = this.tiles.get(m.id);
      if (!t) {
        const time = h('b'), far = h('b'), text = h('span'), bar = h('i');
        const ride = (mode) => () => { app.select({ vehicle: m.id }); app.view(mode); };
        t = { time, far, text, bar, el: h('div', { className: 'mission' }, h('div', { className: 'mission-head' }, h('strong', {}, CLASSES[m.cls]), text, h('button', { onclick: ride('chase') }, 'Chase'), h('button', { onclick: ride('pov') }, 'Driver'), h('button', { title: 'Call it off', onclick: () => app.conn.send('dispatchCancel', { id: m.id }) }, 'Cancel')),
          h('dl', {}, h('dt', {}, 'Response time'), h('dd', {}, time), h('dt', {}, 'Distance remaining'), h('dd', {}, far)), h('div', { className: 'progress' }, bar)) };
        this.tiles.set(m.id, t);
        $('missions').append(t.el);
      }
      const there = m.phase !== 'driving';
      put(t.time, clock(m.elapsed));
      put(t.far, there ? '0 m' : metres(m.distance));
      put(t.text, m.phase === 'lost' ? 'did not get through' : there ? `arrived after ${clock(m.elapsed)}` : 'on the way');
      t.bar.style.width = `${there ? 100 : Math.max(2, 100 * (1 - m.distance / Math.max(1, m.total)))}%`;
      t.el.classList.toggle('there', there);
      t.el.classList.toggle('lost', m.phase === 'lost');
      if (there && !t.end) { t.end = performance.now(); t.el.querySelector('button[title]').hidden = true; if (m.phase !== 'lost') app.toast(`${CLASSES[m.cls]} arrived after ${clock(m.elapsed)}`); }
      if (t.end && performance.now() - t.end > 9000) t.el.hidden = true;
    }
    for (const [id, t] of this.tiles) if (!seen.has(id)) { t.el.remove(); this.tiles.delete(id); }
  }
}
