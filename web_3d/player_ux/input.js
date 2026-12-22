// Every key in one table: what it does, how it is described, and when it is off.
// The cheatsheet is printed from this same table, so the two cannot disagree.

export const KEYS = [
  { group: 'Fly', keys: 'W A S D', text: 'Fly where you look, and sideways' },
  { codes: ['KeyW', 'ArrowUp'], hold: 'forward' }, { codes: ['KeyS', 'ArrowDown'], hold: 'back' },
  { codes: ['KeyA', 'ArrowLeft'], hold: 'left' }, { codes: ['KeyD', 'ArrowRight'], hold: 'right' },
  { group: 'Fly', keys: 'Space / E', text: 'Up', codes: ['Space', 'KeyE'], hold: 'up' },
  { group: 'Fly', keys: 'C / Q', text: 'Down (Ctrl too, in full screen)', codes: ['KeyC', 'KeyQ'], hold: 'down' },
  { group: 'Fly', keys: 'Shift', text: 'Three times as fast', codes: ['ShiftLeft', 'ShiftRight'], hold: 'turbo' },
  { group: 'Fly', keys: 'Wheel', text: 'Fly speed, 3 to 80 m/s' },
  { group: 'Fly', keys: 'Right drag', text: 'Look around' },
  { group: 'Fly', keys: 'V / middle click', text: 'Mouse look on and off', codes: ['KeyV'], action: 'lock' },

  { group: 'Cameras', keys: 'Tab', text: 'Fly or tactical orbit', codes: ['Tab'], action: 'orbit' },
  { group: 'Cameras', keys: 'F', text: 'Chase the selected vehicle', codes: ['KeyF'], action: 'chase' },
  { group: 'Cameras', keys: 'P', text: "Driver's seat", codes: ['KeyP'], action: 'pov' },
  { group: 'Cameras', keys: 'F1 / Home', text: 'Overview; again for street and hero views', codes: ['F1', 'Home'], action: 'bookmark' },
  { group: 'Cameras', keys: 'F11', text: 'Full screen' },

  { group: 'Tools', keys: '1 - 7', text: 'Drop a motorbike, car, van, bus, truck, ambulance, police car' },
  ...[1, 2, 3, 4, 5, 6, 7].map((n) => ({ codes: ['Digit' + n, 'Numpad' + n], action: 'drop', arg: n - 1 })),
  { group: 'Tools', keys: 'Z', text: 'Paint a spawn zone', codes: ['KeyZ'], action: 'tool', arg: 'zone' },
  { group: 'Tools', keys: 'J', text: 'Paint a place that attracts traffic', codes: ['KeyJ'], action: 'tool', arg: 'magnet' },
  { group: 'Tools', keys: 'O', text: 'Cones; drag for a row', codes: ['KeyO'], action: 'tool', arg: 'cone' },
  { group: 'Tools', keys: 'I', text: 'Barriers; drag for a row', codes: ['KeyI'], action: 'tool', arg: 'barrier' },
  { group: 'Tools', keys: 'L', text: 'Change a road or a junction', codes: ['KeyL'], action: 'tool', arg: 'road' },
  { group: 'Tools', keys: 'U', text: 'Send an ambulance or the police', codes: ['KeyU'], action: 'tool', arg: 'rescue' },
  { group: 'Tools', keys: 'T', text: 'Break down or tow a vehicle', codes: ['KeyT'], action: 'tool', arg: 'stall' },
  { group: 'Tools', keys: 'Esc', text: 'Back to selecting', codes: ['Escape'], action: 'escape' },
  { group: 'Tools', keys: 'Del', text: 'Delete what is selected', codes: ['Delete', 'Backspace'], action: 'delete' },
  { group: 'Tools', keys: 'Ctrl Z / Ctrl Y', text: 'Undo, redo any change to the street' },
  { codes: ['KeyZ'], ctrl: true, action: 'undo' }, { codes: ['KeyY'], ctrl: true, action: 'redo' }, { codes: ['KeyZ'], ctrl: true, shift: true, action: 'redo' },

  { group: 'Time', keys: 'K', text: 'Pause', codes: ['KeyK', 'Pause'], action: 'pause' },
  { group: 'Time', keys: '.', text: 'One step of 1/60 s', codes: ['Period'], action: 'step', repeat: true },
  { group: 'Time', keys: '[ and ]', text: 'Slower, faster', codes: ['BracketLeft'], action: 'speed', arg: -1 },
  { codes: ['BracketRight'], action: 'speed', arg: 1 },
  { group: 'Time', keys: 'R', text: 'Start the scenario again', codes: ['KeyR'], action: 'reset' },
  { group: 'Time', keys: 'X', text: 'Remove all vehicles', codes: ['KeyX'], action: 'clear' },

  { group: 'Views', keys: 'M', text: 'Ground: drawn, photo with asphalt, photo only', codes: ['KeyM'], action: 'ground' },
  { group: 'Views', keys: 'B', text: 'Buildings: solid, see-through, hidden', codes: ['KeyB'], action: 'buildings' },
  { group: 'Views', keys: 'N', text: 'Mini-map on and off', codes: ['KeyN'], action: 'radar' },
  { group: 'Views', keys: 'G', text: 'Colour vehicles by speed', codes: ['KeyG'], action: 'heat' },
  { group: 'Views', keys: 'F3', text: 'Physics debugger', codes: ['F3'], action: 'debug' },
  { group: 'Views', keys: 'H', text: 'This list', codes: ['KeyH'], action: 'help' },
];

// Fields that take typing, and sliders, own the keyboard while they have focus.
export const isField = (el) => !!el && (el.isContentEditable || ['INPUT', 'TEXTAREA', 'SELECT'].includes(el.tagName));

export class Input {
  // `act(name, arg)` runs once per key press; held keys are read from `held`.
  constructor(win, act) {
    this.win = win;
    this.act = act;
    this.held = new Set();
    win.addEventListener('keydown', (e) => this.down(e));
    win.addEventListener('keyup', (e) => this.up(e));
    // A key released while another window has focus never reports it.
    win.addEventListener('blur', () => this.held.clear());
    win.document.addEventListener('visibilitychange', () => this.held.clear());
    win.document.addEventListener('focusin', (e) => { if (isField(e.target)) this.held.clear(); });
  }

  down(e) {
    const doc = this.win.document, on = doc.activeElement;
    if (this.owner?.(e)) return;                       // a full-screen panel has the keys
    if (isField(on)) { if (e.code === 'Escape') on.blur(); return; }
    // Ctrl+W closes the tab and cannot be prevented, so Ctrl only flies in full screen.
    if ((e.code === 'ControlLeft' || e.code === 'ControlRight') && doc.fullscreenElement) { this.held.add('down'); return; }
    // With a button focused, Tab, Space and Enter keep their usual meaning.
    if (on && on !== doc.body && on.tagName === 'BUTTON' && ['Tab', 'Space', 'Enter'].includes(e.code)) return;
    if (e.altKey || e.metaKey && !e.ctrlKey && !['KeyZ', 'KeyY'].includes(e.code)) return;
    const ctrl = (e.ctrlKey || e.metaKey) && !this.held.has('down');
    const k = KEYS.find((b) => b.codes?.includes(e.code) && !!b.ctrl === ctrl && (b.shift === undefined ? !(ctrl && e.shiftKey) : b.shift === e.shiftKey));
    if (!k) return;
    e.preventDefault();
    if (k.hold) this.held.add(k.hold);
    else if (!e.repeat || k.repeat) this.act(k.action, k.arg);
  }

  up(e) {
    if (e.code === 'ControlLeft' || e.code === 'ControlRight') this.held.delete('down');
    for (const b of KEYS) if (b.hold && b.codes.includes(e.code)) this.held.delete(b.hold);
  }
}
