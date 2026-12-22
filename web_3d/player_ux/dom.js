// The few building blocks all panels are made of.
export const $ = (id) => document.getElementById(id);
export const h = (tag, props = {}, ...kids) => {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(props)) {
    if (k.startsWith('on')) e.addEventListener(k.slice(2), v);
    else if (k in e && k !== 'list') e[k] = v;
    else e.setAttribute(k, v);
  }
  e.append(...kids.flat().filter((x) => x !== null && x !== undefined));
  return e;
};
export const put = (el, text) => { text = String(text); if (el.textContent !== text) el.textContent = text; };
export const press = (el, on) => { on = String(!!on); if (el.getAttribute('aria-pressed') !== on) el.setAttribute('aria-pressed', on); };
export const sentence = (s = 'Refused') => s[0].toUpperCase() + s.slice(1);

// A labelled slider. While it is being dragged, news from the server does not move it.
export function slider(label, { min, max, step, show, send, wait = 60 }) {
  const out = h('output'), input = h('input', { type: 'range', min, max, step });
  const paint = () => { out.value = show(+input.value); input.style.setProperty('--fill', `${(input.value - min) / (max - min) * 100}%`); };
  let busy = -1e9, queued = 0, later = 0;
  input.addEventListener('input', () => {
    paint();
    busy = performance.now();
    clearTimeout(queued);
    queued = setTimeout(() => send(+input.value), wait);
  });
  input.addEventListener('pointerup', () => input.blur());         // give the keys back to flying
  const el = h('label', { className: 'field' }, h('span', {}, label), out, input);
  el.set = (v) => {
    clearTimeout(later);
    const left = busy + 700 + wait - performance.now();
    if (left > 0) later = setTimeout(() => el.set(v), left);
    else if (+input.value !== v) { input.value = v; paint(); }
  };
  el.input = input;
  paint();
  return el;
}
export function check(label, send) {
  const input = h('input', { type: 'checkbox', onchange: () => { send(input.checked); input.blur(); } });
  const el = h('label', { className: 'check' }, input, label);
  el.set = (v) => { input.checked = v; };
  return el;
}
export function segments(options, choose, label) {
  const el = h('div', { className: 'seg', role: 'group' });
  el.setAttribute('aria-label', label);
  const buttons = options.map(([value, text]) => { const b = h('button', { onclick: () => choose(value) }, text); el.append(b); return [value, b]; });
  el.set = (v) => buttons.forEach(([value, b]) => press(b, value === v));
  return el;
}

// Line icons on a 24 by 24 grid.
const ICONS = {
  select: 'M5 3l13 9-6 1.2L9 19z', zone: 'M4 7l5 5-5 5M10 7l5 5-5 5M16 7l5 5-5 5', magnet: 'M5 4v8a7 7 0 0014 0V4h-4.6v8a2.4 2.4 0 01-4.8 0V4zM5 8h4.6M14.4 8H19',
  drop: 'M3 16v-3.4l2-.8L7 7.5h8.5L18.6 12l2.4.8V16zM5.2 16a1.9 1.9 0 103.8 0M15 16a1.9 1.9 0 103.8 0M6.5 11.5h10', cone: 'M4 20h16M7 20l4-15h2l4 15M9.2 12h5.6M8 16h8', barrier: 'M3 7h18v6H3zM6 13v7M18 13v7M7 7l-3 6M12.5 7l-3 6M18 7l-3 6',
  stall: 'M12 4l9 16H3zM12 10v5M12 17.6v.4', road: 'M8 3L4 21M16 3l4 18M12 4v3M12 10.5v3M12 17v3', rescue: 'M4 19h16M6 19v-6a6 6 0 0112 0v6M12 3V1.5M4.5 6.5l-1.2-1M19.5 6.5l1.2-1M12 10.5v5M9.5 13h5', erase: 'M8 20h12M6.5 18.5L3.6 15.6a1.5 1.5 0 010-2.1L13 4l7 7-8.5 9H8zM8.5 8.6l7 7',
  undo: 'M8 5L4 9l4 4M4 9h9.5a5.5 5.5 0 010 11H9', redo: 'M16 5l4 4-4 4M20 9h-9.5a5.5 5.5 0 000 11H15',
  globe: 'M12 3a9 9 0 100 18 9 9 0 000-18zM3 12h18M12 3c3 2.6 4 5.6 4 9s-1 6.4-4 9c-3-2.600-4-5.600-4-9s1-6.400 4-9z', save: 'M12 3v12M7.500 11l4.500 4.500 4.500-4.500M4 20h16', load: 'M12 16V4M7.500 8L12 3.500 16.500 8M4 20h16',
  ground: 'M3 8l9-4.500L21 8l-9 4.500zM3 12.500l9 4.500 9-4.500M3 17l9 4.500 9-4.500', buildings: 'M4 21V9h7v12M11 21V4h9v17M2 21h20M7 12.500v.1M7 16.500v.1M14 8h.1M17 8h.1M14 12h.1M17 12h.1M14 16h.1M17 16h.1',
  heat: 'M12 21a6.500 6.500 0 006.500-6.500c0-5-4.500-6.500-4-11.500-4 1.500-5.500 5-5 8-1.300-.5-2-1.800-2-3-1.300 1.700-2 4-2 6.500A6.500 6.500 0 0012 21z', radar: 'M12 3a9 9 0 100 18 9 9 0 000-18zM12 12l6-6M12 8a4 4 0 104 4', debug: 'M4 6h16v12H4zM4 10h16M9 6v12M14.500 14h.1', keys: 'M3 7h18v10H3zM6.500 10.500h.1M10 10.500h.1M13.500 10.500h.1M17 10.500h.1M8 14h8',
  play: 'M7 4l13 8-13 8z', pause: 'M8 4v16M16 4v16', step: 'M5 5l9 7-9 7zM18 5v14',
};
export function icon(name) {
  const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg'), p = document.createElementNS('http://www.w3.org/2000/svg', 'path');
  s.setAttribute('viewBox', '0 0 24 24');
  s.setAttribute('aria-hidden', 'true');
  p.setAttribute('d', ICONS[name]);
  s.append(p);
  return s;
}

const POINTS = ['east', 'north-east', 'north', 'north-west', 'west', 'south-west', 'south', 'south-east'];
export const compass = (yaw) => POINTS[((Math.round(yaw / (Math.PI / 4)) % 8) + 8) % 8];
// An arrow that points where a yaw points on a map with north up.
export const arrowOf = (yaw) => '→↗↑↖←↙↓↘'[((Math.round(yaw / (Math.PI / 4)) % 8) + 8) % 8];
