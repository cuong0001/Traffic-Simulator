// Aerial photo for the ground of a real place: finds the tiles that cover it,
// joins them, and redraws them so that a metre on the picture is a metre on the
// ground. Same projection as the roads and buildings (osm/geo.js).
import { Local, TILE, mosaic, tileX, tileY } from '../osm/geo.js';

export const MARGIN = 45;           // m of picture outside the circle
export const SOURCES = [
  { name: 'aerial photo', credit: 'Imagery © Esri, Maxar, Earthstar Geographics', best: 18,
    url: (z, x, y) => `https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/${z}/${y}/${x}?blankTile=false` },
  { name: 'street map', credit: '© CARTO, © OpenStreetMap contributors', best: 18, url: (z, x, y) => `https://${'abcd'[(x + y) % 4]}.basemaps.cartocdn.com/rastertiles/voyager_nolabels/${z}/${x}/${y}.png` },
];

const fromNet = async (url, signal) => {
  const r = await fetch(url, { signal, mode: 'cors' });
  if (!r.ok) throw new Error(String(r.status));
  return createImageBitmap(await r.blob());
};

// Which part of the joined tiles each strip of the finished picture comes from.
// x is linear in longitude; y is not in Mercator, so rows are cut in thin strips.
export function strips(place, size, m, strip = 16) {
  const local = new Local(place.lat, place.lon), half = place.radius + MARGIN;
  const px = (x) => (tileX(local.lonAt(x), m.z) - m.x0) * TILE, py = (y) => (tileY(local.latAt(y), m.z) - m.y0) * TILE;
  const out = [];
  for (let v = 0; v < size; v += strip) {
    const h = Math.min(strip, size - v), y = (q) => half - q / size * 2 * half;
    out.push({ v, h, sx: px(-half), sw: px(half) - px(-half), sy: py(y(v)), sh: py(y(v + h)) - py(y(v)) });
  }
  return out;
}

// {canvas, half, source, zoom}, or null when no picture can be had. `onTile(done, all)` reports progress.
export async function stitch(place, { signal, onTile = () => {}, sources = SOURCES, load = fromNet, size = 2048, wait = 12000, canvas = (w, h) => Object.assign(document.createElement('canvas'), { width: w, height: h }) } = {}) {
  const local = new Local(place.lat, place.lon), half = place.radius + MARGIN;
  for (const source of sources) {
    for (let best = source.best, last = 0; best >= 16; best = last - 1) {
      const m = mosaic(local, half, best);
      last = m.z;
      const stop = new AbortController(), cancel = () => stop.abort(), timer = setTimeout(cancel, wait);
      signal?.addEventListener('abort', cancel, { once: true });
      let done = 0, missing = 0;
      const sheet = canvas(m.nx * TILE, m.ny * TILE), g = sheet.getContext('2d'), jobs = [];
      for (let j = 0; j < m.ny; j++) for (let i = 0; i < m.nx; i++) jobs.push((async () => {
        const url = source.url(m.z, m.x0 + i, m.y0 + j);
        const tile = await load(url, stop.signal).catch(() => stop.signal.aborted ? null : load(url, stop.signal).catch(() => null));
        if (tile) g.drawImage(tile, i * TILE, j * TILE); else ++missing;
        onTile(++done, m.nx * m.ny);
      })());
      await Promise.all(jobs);
      clearTimeout(timer);
      signal?.removeEventListener('abort', cancel);
      if (signal?.aborted) throw new DOMException('cancelled', 'AbortError');
      if (missing) {
        if (stop.signal.aborted || missing === jobs.length && last <= 17) break;             // the server is away: ask another
        continue;                                                                            // not photographed this closely: step back
      }
      const picture = canvas(size, size), p = picture.getContext('2d');
      p.imageSmoothingQuality = 'high';
      for (const s of strips(place, size, m)) p.drawImage(sheet, s.sx, s.sy, s.sw, s.sh, 0, s.v, size, s.h);
      return { canvas: picture, half, source, zoom: m.z };
    }
  }
  return null;
}
