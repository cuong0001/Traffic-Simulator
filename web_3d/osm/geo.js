// One projection for roads, buildings and imagery: metres on the plane that
// touches the Earth at the centre of the circle. x east, y north.
export const EARTH = 6378137;
const RAD = Math.PI / 180;

export class Local {
  constructor(lat, lon) {
    this.lat = lat;
    this.lon = lon;
    this.k = Math.cos(lat * RAD);
  }
  x(lon) {
    let d = lon - this.lon;
    if (d > 180) d -= 360; else if (d < -180) d += 360;  // across the date line
    return EARTH * d * RAD * this.k;
  }
  y(lat) { return EARTH * (lat - this.lat) * RAD; }
  lonAt(x) { return this.lon + x / (EARTH * this.k * RAD); }
  latAt(y) { return this.lat + y / (EARTH * RAD); }
}

// Web Mercator, in tiles at zoom z. Fractions are positions inside a tile.
export const TILE = 256;
export const tileX = (lon, z) => (lon + 180) / 360 * 2 ** z;
export const tileY = (lat, z) => (1 - Math.asinh(Math.tan(lat * RAD)) / Math.PI) / 2 * 2 ** z;
export const lonOfTile = (x, z) => x / 2 ** z * 360 - 180;
export const latOfTile = (y, z) => Math.atan(Math.sinh(Math.PI * (1 - 2 * y / 2 ** z))) / RAD;
export const metresPerPixel = (lat, z) => 2 * Math.PI * EARTH * Math.cos(lat * RAD) / (TILE * 2 ** z);

// The tiles that cover a square of half-width `half` metres around the centre:
// the finest zoom up to `best` that needs no more than `cap` tiles a side.
export function mosaic(local, half, best = 18, cap = 6) {
  for (let z = best; ; --z) {
    const x0 = Math.floor(tileX(local.lonAt(-half), z)), x1 = Math.floor(tileX(local.lonAt(half), z));
    const y0 = Math.floor(tileY(local.latAt(half), z)), y1 = Math.floor(tileY(local.latAt(-half), z));
    if (x1 - x0 < cap && y1 - y0 < cap) return { z, x0, y0, nx: x1 - x0 + 1, ny: y1 - y0 + 1 };
  }
}
