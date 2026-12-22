// Downloads map data from public Overpass servers. They are shared and often
// busy, so each gets a limited wait and the next is tried.
import { overpassQuery } from './spec.js';

export const MIRRORS = ['https://overpass-api.de/api/interpreter', 'https://overpass.private.coffee/api/interpreter', 'https://overpass.kumi.systems/api/interpreter', 'https://lz4.overpass-api.de/api/interpreter'];
const WAIT = 45000;  // ms per server

export class MapError extends Error {}

const host = url => new URL(url).host;

export async function download({ lat, lon, radius }, { signal, onStep = () => {}, mirrors = MIRRORS, fetcher = fetch, wait = WAIT } = {}) {
  const body = 'data=' + encodeURIComponent(overpassQuery(lat, lon, radius)), failed = [];
  for (const url of mirrors) {
    onStep(failed.length ? `${failed.at(-1)}. Trying ${host(url)}…` : `Asking ${host(url)}…`);
    // AbortSignal.any is recent; this does the same with one controller.
    const stop = new AbortController(), cancel = () => stop.abort(), timer = setTimeout(cancel, wait);
    signal?.addEventListener('abort', cancel, { once: true });
    try {
      if (signal?.aborted) cancel();
      const r = await fetcher(url, { method: 'POST', body, signal: stop.signal, headers: { 'Content-Type': 'application/x-www-form-urlencoded' } });
      if (!r.ok) { failed.push(`${host(url)} ${r.status === 429 ? 'is limiting requests' : r.status >= 500 ? 'is overloaded' : `answered ${r.status}`}`); continue; }
      const text = await r.text();
      let json;
      // An overloaded server may send an error page with status 200.
      try { json = JSON.parse(text); } catch { failed.push(`${host(url)} is out of order`); continue; }
      if (json.remark && /error|timed out/i.test(json.remark)) { failed.push(`${host(url)} ran out of time`); continue; }
      if (!json.elements?.some(e => e.type === 'way' && e.tags?.highway)) throw new MapError('There are no roads for cars inside this circle. Move it or make it larger.');
      return json;
    } catch (e) {
      if (signal?.aborted || e instanceof MapError) throw e;
      failed.push(`${host(url)} ${stop.signal.aborted ? 'did not answer in time' : 'cannot be reached'}`);
    } finally {
      clearTimeout(timer);
      signal?.removeEventListener('abort', cancel);
    }
  }
  throw new MapError(`No map server could answer: ${failed.join('; ')}. They are shared and often busy. Wait a minute and try again, or open one of the ready-made places.`);
}
