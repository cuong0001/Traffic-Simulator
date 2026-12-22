// The internet as the browser tests see it: map servers, tiles and the place
// search, answered from here. `net.overpass`, `net.photo` and so on can be
// replaced to make a server slow, busy or absent.
import { deflateSync } from 'node:zlib';
import { Local, metresPerPixel } from '../../web_3d/osm/geo.js';

// A 256 x 256 picture in one colour, or whatever `at(x, y)` says.
export function png(at) {
  const row = 1 + 256 * 3, raw = Buffer.alloc(row * 256);
  for (let y = 0; y < 256; y++) for (let x = 0; x < 256; x++) raw.set(at(x, y), y * row + 1 + x * 3);
  const crcs = Array.from({ length: 256 }, (_, n) => { for (let k = 0; k < 8; k++) n = n & 1 ? 0xedb88320 ^ (n >>> 1) : n >>> 1; return n >>> 0; });
  const chunk = (type, data) => {
    const body = Buffer.concat([Buffer.from(type), data]), out = Buffer.alloc(body.length + 8);
    out.writeUInt32BE(data.length, 0);
    body.copy(out, 4);
    out.writeUInt32BE((body.reduce((c, b) => crcs[(c ^ b) & 255] ^ (c >>> 8), 0xffffffff) ^ 0xffffffff) >>> 0, body.length + 4);
    return out;
  };
  const head = Buffer.alloc(13);
  head.writeUInt32BE(256, 0); head.writeUInt32BE(256, 4); head[8] = 8; head[9] = 2;
  return Buffer.concat([Buffer.from([137, 80, 78, 71, 13, 10, 26, 10]), chunk('IHDR', head), chunk('IDAT', deflateSync(raw)), chunk('IEND', Buffer.alloc(0))]);
}
const plain = (r, g, b) => png(() => [r, g, b]);
// Photo tiles in two greys, like a chess board: their edges can be found again on the ground.
const LIGHT = plain(200, 200, 200), DARK = plain(60, 60, 60), STREETS = plain(238, 236, 230);

// A town as the map server would describe it: two main roads that cross at
// lights, a side street, houses, a park and a pond.
export function town(lat, lon) {
  const at = new Local(lat, lon), nodes = [], ways = [];
  let id = 1;
  const node = (x, y, tags) => { nodes.push({ type: 'node', id: id++, lat: at.latAt(y), lon: at.lonAt(x), ...(tags && { tags }) }); return id - 1; };
  const road = (tags, refs) => ways.push({ type: 'way', id: id++, nodes: refs, tags });
  const area = (tags, pts) => ways.push({ type: 'way', id: id++, tags, geometry: [...pts, pts[0]].map(([x, y]) => ({ lat: at.latAt(y), lon: at.lonAt(x) })) });
  const middle = node(0, 0, { highway: 'traffic_signals' }), corner = node(150, 0), far = node(0, 160);
  road({ highway: 'primary', name: 'Long Street', lanes: '4', maxspeed: '50' }, [node(-700, 0), middle, corner, node(700, 0)]);
  road({ highway: 'secondary', name: 'Cross Street', lanes: '2' }, [node(0, -700), middle, far, node(0, 700)]);
  road({ highway: 'residential', name: 'Back Lane' }, [corner, node(150, 160), far]);
  for (const [x, y, levels] of [[30, 30, 4], [70, 40, 9], [-60, 40, 3], [-60, -50, 12], [60, -50, 2]]) area({ building: 'yes', 'building:levels': String(levels) }, [[x, y], [x + 22, y], [x + 22, y + 16], [x, y + 16]]);
  area({ leisure: 'park' }, [[-200, 40], [-110, 40], [-110, 130], [-200, 130]]);
  area({ natural: 'water' }, [[-180, 60], [-150, 60], [-150, 90], [-180, 90]]);
  return { osm3s: { timestamp_osm_base: '2026-01-01T00:00:00Z' }, elements: [{ type: 'area', id: 1, tags: { 'ISO3166-1': 'FR' } }, ...ways, ...nodes] };
}

export class FakeNet {
  constructor() {
    this.asked = [];                         // hosts, in order
    this.quiet();
  }
  // Everything answers at once.
  quiet() {
    this.overpass = (query) => { const [, , lat, lon] = /around:(\d+),([-\d.]+),([-\d.]+)/.exec(query); return { json: town(+lat, +lon) }; };
    this.photo = (z, x, y) => ({ body: (x + y) % 2 ? LIGHT : DARK, contentType: 'image/png' });
    this.streets = () => ({ body: STREETS, contentType: 'image/png' });
    this.search = () => ({ json: [{ lat: '48.8738', lon: '2.2950', display_name: 'Place Charles de Gaulle, Paris, France' }, { lat: '10.0', lon: '20.0', display_name: 'Another place' }] });
  }
  count(host) { return this.asked.filter((h) => h.includes(host)).length; }
  async attach(page) {
    await page.route((url) => url.hostname !== '127.0.0.1', async (route) => {
      const url = new URL(route.request().url()), n = url.pathname.split('/').filter(Boolean);
      this.asked.push(url.hostname);
      let r;
      if (/overpass/.test(url.hostname)) r = await this.overpass(decodeURIComponent(route.request().postData() ?? '').replace(/\+/g, ' '), url.hostname);
      else if (/arcgisonline/.test(url.hostname)) r = await this.photo(...[n.at(-3), n.at(-1), n.at(-2)].map(Number));
      else if (/nominatim/.test(url.hostname)) r = await this.search(url.searchParams.get('q'));
      else r = await this.streets(url.hostname);
      if (!r) return route.abort('internetdisconnected').catch(() => {});
      return route.fulfill({ status: 200, ...r, headers: { 'Access-Control-Allow-Origin': '*' } }).catch(() => {});     // the page may have given up by now
    });
  }
}
export { metresPerPixel };
