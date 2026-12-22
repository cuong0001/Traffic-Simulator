// Before and after: the numbers of the last half minute, and how far they have
// moved from the ones the player pinned.
import { $, h, press, put } from './dom.js';

// `better`: +1 when more is better. `relative`: whether a change in per cent says anything.
export const KPIS = [
  { key: 'speed', id: 'k-speed', name: 'Mean km/h', better: 1, digits: 1, title: 'Mean speed of all vehicles over the last 30 s' },
  { key: 'flow', id: 'k-flow', name: 'Per minute', better: 1, digits: 0, title: 'Vehicles that finished their trip, per minute' },
  { key: 'delay', id: 'k-delay', name: 'Delay s', better: -1, digits: 1, title: 'Time lost per vehicle on the road compared with an empty street' },
  { key: 'congested', id: 'k-jam', name: 'Congested %', better: -1, digits: 0, title: 'Share of vehicles slower than 10 km/h' },
];
export const readings = (kpi) => ({ speed: kpi.speed, flow: kpi.flow, delay: kpi.delay, congested: kpi.congested * 100 });

// {text, good}: good is 1, -1, or 0 when the change is too small to matter.
export function change(k, now, then) {
  const d = now - then, least = 0.5 * 10 ** -k.digits;
  if (Math.abs(d) < Math.max(least, Math.abs(then) * 0.01)) return { text: 'no change', good: 0 };
  const sign = d > 0 ? '+' : '−', size = Math.abs(d).toFixed(k.digits), pct = k.key !== 'congested' && Math.abs(then) > 0.5 ? ` (${sign}${Math.round(Math.abs(d / then) * 100)}%)` : k.key === 'congested' ? ' pts' : '';
  return { text: `${d > 0 ? '▲' : '▼'} ${sign}${size}${pct}`, good: Math.sign(d) * k.better };
}

export class Baseline {
  constructor(app) {
    this.app = app;
    this.pinned = null;
    this.now = null;
    this.tiles = KPIS.map((k) => {
      const value = h('dd', { id: k.id }, '0'), delta = h('dd', { className: 'delta', hidden: true });
      return { k, value, delta, el: h('div', { title: k.title }, h('dt', {}, k.name), value, delta) };
    });
    $('k-fps').parentElement.before(...this.tiles.map((t) => t.el));
    this.button = h('button', { id: 'pin', title: 'Keep these numbers and show what your changes do to them', onclick: () => this.toggle() }, 'Pin Baseline');
    $('kpis').after(this.button);
  }
  toggle() {
    if (this.pinned) this.pinned = null;
    else if (!this.now || this.span < 10) { this.app.toast('Let the traffic run for a few seconds first'); return; }
    else { this.pinned = { ...this.now }; this.app.toast('Baseline pinned. Change something and watch the numbers.'); }
    this.paint();
  }
  forget() { this.pinned = null; this.now = null; this.span = 0; this.paint(); }
  update(kpi) { this.now = readings(kpi); this.span = kpi.span; this.paint(); }
  paint() {
    put(this.button, this.pinned ? 'Unpin Baseline' : 'Pin Baseline');
    press(this.button, !!this.pinned);
    for (const { k, value, delta } of this.tiles) {
      const v = this.now?.[k.key] ?? 0;
      put(value, v.toFixed(k.digits));
      delta.hidden = !this.pinned;
      if (!this.pinned) continue;
      const c = change(k, v, this.pinned[k.key]);
      put(delta, c.text);
      delta.className = `delta ${c.good > 0 ? 'good' : c.good < 0 ? 'bad' : ''}`;
      delta.title = `Pinned at ${this.pinned[k.key].toFixed(k.digits)}`;
    }
  }
}
