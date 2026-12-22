// Page-side road geometry against numbers that can be worked out by hand.
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Ribbon, RoadMap } from '../../web_3d/render_3d/roadmap.js';

const line = (id, x0, y0, x1, y1, width, more = {}) => {
  const len = Math.hypot(x1 - x0, y1 - y0), yaw = Math.atan2(y1 - y0, x1 - x0), n = Math.ceil(len / 2), pts = [];
  for (let i = 0; i <= n; i++) pts.push(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, 0, yaw);
  return { id, len, width, lanes: 2, pts, links: [], limits: [], connector: false, start: -1, end: -1, ...more };
};
const near = (a, b, tol, what) => assert.ok(Math.abs(a - b) <= tol, `${what ?? ''} ${a} should be ${b} +- ${tol}`);

test('a ribbon maps to the world and back', () => {
  const r = new Ribbon(line(0, 10, 0, 10, 100, 7));
  const p = r.at(30, 2);                   // northbound, so right is east
  near(p.x, 12, 1e-9); near(p.y, 30, 1e-9);
  const q = r.project(12, 30);
  near(q.s, 30, 1e-9); near(q.d, 2, 1e-9);
  assert.equal(q.off, 0);
  near(r.project(10, 104).off, 4, 1e-9);
  near(r.at(-5).y, -5, 1e-9, 'straight on before the start');
});

const pair = (gap) => ({
  bounds: [0, -10, 100, 10], junctions: [], busStops: [],
  edges: [line(0, 0, -(gap / 2 + 3.5), 100, -(gap / 2 + 3.5), 7), line(1, 100, gap / 2 + 3.5, 0, gap / 2 + 3.5, 7)],
});

test('locate finds the right carriageway and nothing off the road', () => {
  const m = new RoadMap(pair(2));
  assert.equal(m.locate(50, -4).edge, 0);
  assert.equal(m.locate(50, 4).edge, 1);
  near(m.locate(50, -5.5).d, 1, 1e-9);
  near(m.locate(50, 5.5).d, 1, 1e-9);
  assert.equal(m.locate(50, 0), null, 'the median');
  assert.equal(m.locate(50, 40), null);
  assert.equal(m.locate(140, -4), null);
});

test('distance to the kerb is exact beside a straight road', () => {
  const m = new RoadMap(pair(2)), f = m.distanceField(20);
  near(f.sample(50.3, -3.5), -2.5, 1e-4, 'on the carriageway');
  near(f.sample(50.3, -8), 0, 1e-4, 'right kerb');
  near(f.sample(50.3, -11.25), 3.25, 1e-4, 'pavement');
  assert.ok(f.sample(50, 0) > 0.5, 'a 2 m median is raised');
  assert.equal(f.side[Math.round(-8.5 - f.oy + -2) * f.nx + Math.round(50 - f.ox)], 1);
  assert.equal(f.side[Math.round(0 - f.oy) * f.nx + Math.round(50 - f.ox)], -1, 'the median is on the left of both');
});

test('a narrow gap is paint, not a kerb', () => {
  const m = new RoadMap(pair(0.8)), f = m.distanceField(20);
  for (let y = -3; y <= 3; y += 0.1) assert.ok(f.sample(50, y) < 0, `asphalt at y=${y}`);
});

test('cut surfaces add up to the area of the road', () => {
  const m = new RoadMap(pair(2)), f = m.distanceField(20);
  let area = 0, up = true, tri = [];
  f.band(-999, 0, null, (x, y) => {
    tri.push([x, y]);
    if (tri.length === 3) {
      const [a, b, c] = tri, s = ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / 2;
      if (s < -1e-9) up = false;
      area += s; tri = [];
    }
  });
  near(area, 1400, 20, 'two carriageways of 100 x 7 m');
  assert.ok(up, 'every triangle faces up');
  let length = 0;
  f.contour(0, (a, b) => { length += Math.hypot(a[0] - b[0], a[1] - b[1]); });
  near(length, 2 * (100 + 100 + 7 + 7), 8, 'kerb length');
});
