// Starts the real traffic_sandbox program on a free port and talks to it like a page does.
// SANDBOX_EXE points at the program when it is not in build/.
import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { existsSync } from 'node:fs';
import net from 'node:net';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { decodeSnapshot } from '../../web_3d/render_3d/stream.js';

export const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..');
export const exe = process.env.SANDBOX_EXE
  ?? ['build/traffic_sandbox.exe', 'build/traffic_sandbox'].map((p) => path.join(root, p)).find(existsSync);

const freePort = () => new Promise((done) => {
  const s = net.createServer().listen(0, '127.0.0.1', () => { const { port } = s.address(); s.close(() => done(port)); });
});
export const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

export class Page {
  static async open(port) {
    const p = new Page();
    p.ws = new WebSocket(`ws://127.0.0.1:${port}/ws`);
    p.ws.binaryType = 'arraybuffer';
    p.seen = [];
    p.shots = [];
    p.rid = 1;
    p.ws.onmessage = (e) => {
      if (typeof e.data === 'string') p.seen.push(JSON.parse(e.data));
      else p.shots.push(decodeSnapshot(e.data));
    };
    await new Promise((ok, bad) => { p.ws.onopen = ok; p.ws.onerror = bad; });
    await p.until(() => p.last('items'));
    return p;
  }
  last(t) { return this.seen.findLast((m) => m.t === t); }
  async until(f, ms = 15000) {
    const end = Date.now() + ms;
    for (;;) {
      const v = f();
      if (v) return v;
      if (Date.now() > end) throw new Error('timed out waiting for ' + f);
      await sleep(5);
    }
  }
  async send(c, fields = {}) {
    const rid = this.rid++;
    this.ws.send(JSON.stringify({ c, rid, ...fields }));
    return this.until(() => this.seen.find((m) => m.t === 'reply' && m.rid === rid));
  }
  async fresh(t) { const n = this.seen.length; return this.until(() => this.seen.slice(n).find((m) => m.t === t)); }
  async shot() { const n = this.shots.length; return this.until(() => this.shots[n]); }
  close() { this.ws.close(); }
}

export async function start(...args) {
  assert.ok(exe, 'build traffic_sandbox first, or set SANDBOX_EXE');
  const port = await freePort();
  const server = spawn(exe, ['--port', String(port), '--no-open', ...args], { cwd: root });
  await new Promise((ok, bad) => {
    server.stdout.on('data', (d) => String(d).includes('running') && ok());
    server.on('exit', (code) => bad(new Error('server exited with ' + code)));
  });
  return { port, open: () => Page.open(port), stop: () => server.kill() };
}
