// Overpass JSON -> DynamicMapSpec, the one format the simulator reads. The
// picker, the preset script and saved files all go through here.
import { Local } from './geo.js';

export const FORMAT = 'traffic-sandbox-map', VERSION = 1;
export const CREDIT = '© OpenStreetMap contributors';
export const ROADS = ['motorway', 'trunk', 'primary', 'secondary', 'tertiary', 'unclassified', 'residential', 'living_street',
  'motorway_link', 'trunk_link', 'primary_link', 'secondary_link', 'tertiary_link'];

// Countries and territories that drive on the left, by ISO 3166-1 code.
const LEFT = new Set(('AG AI AU BB BD BM BN BS BT BW CC CK CX CY DM FJ FK GB GD GG GY HK ID IE IM IN JE JM JP KE KI KN KY LC LK LS ' +
  'MO MS MT MU MV MW MY MZ NA NF NP NR NU NZ PG PK PN SB SC SG SH SR SZ TC TH TK TL TO TT TV TZ UG VC VG VI WS ZA ZM ZW').split(' '));

export function overpassQuery(lat, lon, radius) {
  const at = r => `(around:${Math.round(r)},${lat.toFixed(6)},${lon.toFixed(6)})`, R = at(radius), wide = at(radius + 40);
  return `[out:json][timeout:40];
is_in(${lat.toFixed(6)},${lon.toFixed(6)})->.here;
area.here["ISO3166-1"]->.country;
.country out tags;
way${wide}[highway~"^(${ROADS.join('|')})$"]->.roads;
.roads out body;
node(w.roads);
out body;
node${wide}[highway~"^(bus_stop|traffic_signals)$"];
out body;
(way${wide}[building];relation${wide}[building][type=multipolygon];);
out geom;
(
way${wide}[leisure=park];relation${wide}[leisure=park][type=multipolygon];
way${wide}[landuse~"^(grass|forest|meadow)$"];
way${wide}[natural=water];relation${wide}[natural=water][type=multipolygon];
way${wide}[waterway=riverbank];
);
out geom;`;
}

const int = s => { const n = parseInt(s, 10); return n > 0 && n < 20 ? n : 0; };
const metres = s => { const n = parseFloat(String(s).replace(',', '.')); return n > 0 ? (/ft|'/.test(s) ? n * 0.3048 : n) : 0; };
export function speedOf(tag) {
  if (!tag) return 0;
  if (tag === 'walk' || /living_street/.test(tag)) return 10;
  const n = parseFloat(tag);
  if (n > 0) return Math.min(130, Math.round(/mph/.test(tag) ? n * 1.609 : n));
  return { urban: 50, rural: 90, motorway: 120, trunk: 100 }[tag.split(':')[1]] || 0;
}
const round = v => Math.round(v * 100) / 100;

// Outer rings of a multipolygon, joined from ways that meet end to end.
function outerRings(rel) {
  const parts = (rel.members || []).filter(m => m.role !== 'inner' && m.geometry?.length > 1).map(m => m.geometry.filter(Boolean));
  const same = (a, b) => a.lat === b.lat && a.lon === b.lon, rings = [];
  while (parts.length) {
    const ring = parts.pop();
    for (let grew = true; grew && !same(ring[0], ring.at(-1));) {
      grew = false;
      for (let i = 0; i < parts.length; ++i) {
        const p = parts[i], end = ring.at(-1);
        if (same(p[0], end)) ring.push(...p.slice(1));
        else if (same(p.at(-1), end)) ring.push(...p.reverse().slice(1));
        else continue;
        parts.splice(i, 1);
        grew = true;
        break;
      }
    }
    if (ring.length > 3) rings.push(ring);
  }
  return rings;
}

export function toSpec(osm, { lat, lon, radius, name = '' }) {
  const local = new Local(lat, lon), nodes = new Map(), spec = {
    format: FORMAT, version: VERSION, name, lat, lon, radius, drive: 'right',
    credit: CREDIT, taken: osm.osm3s?.timestamp_osm_base || '', ways: [], controls: [], buildings: [], areas: [],
  };
  const elements = osm.elements || [];
  for (const e of elements) {
    if (e.type === 'node') nodes.set(e.id, e);
    if (e.type === 'area' && e.tags && (e.tags.driving_side === 'left' || LEFT.has(e.tags['ISO3166-1']))) spec.drive = 'left';
  }

  const used = new Set();
  for (const e of elements) {
    const t = e.tags;
    if (e.type !== 'way' || !t || !ROADS.includes(t.highway) || !e.nodes || t.area === 'yes') continue;
    if (/^(no|private)$/.test(t.access || '') || /^(no|private)$/.test(t.motor_vehicle || '')) continue;
    let ids = e.nodes.filter(id => nodes.has(id));
    if (ids.length < 2) continue;
    const roundabout = t.junction === 'roundabout' || t.junction === 'circular';
    const oneway = roundabout || /^(yes|1|true|-1|reverse)$/.test(t.oneway || '') || (/^motorway/.test(t.highway) && t.oneway !== 'no');
    if (/^(-1|reverse)$/.test(t.oneway || '')) ids = ids.reverse();
    const w = { id: e.id, kind: t.highway.replace('_link', ''), nodes: ids, pts: ids.flatMap(id => [round(local.x(nodes.get(id).lon)), round(local.y(nodes.get(id).lat))]) };
    if (t.highway.endsWith('_link')) w.link = true;
    if (t.name) w.name = t.name;
    if (oneway) w.oneway = true;
    if (roundabout) w.roundabout = true;
    if (int(t.lanes)) w.lanes = int(t.lanes);
    if (int(t['lanes:forward'])) w.fwd = int(t['lanes:forward']);
    if (int(t['lanes:backward'])) w.bwd = int(t['lanes:backward']);
    if (speedOf(t.maxspeed)) w.speed = speedOf(t.maxspeed);
    if (metres(t.width)) w.width = metres(t.width);
    const layer = parseInt(t.layer, 10) || 0, tunnel = t.tunnel && t.tunnel !== 'no', bridge = t.bridge && t.bridge !== 'no';
    if (tunnel || bridge || layer) w.level = tunnel ? Math.min(-1, layer) : bridge ? Math.max(1, layer) : layer;
    spec.ways.push(w);
    for (const id of ids) used.add(id);
  }

  const kinds = { traffic_signals: 'signals', crossing: 'crossing', bus_stop: 'bus_stop', give_way: 'give_way', stop: 'stop' };
  for (const n of nodes.values()) {
    const kind = kinds[n.tags?.highway];
    if (!kind || (kind !== 'bus_stop' && !used.has(n.id))) continue;
    const c = { kind, node: n.id, x: round(local.x(n.lon)), y: round(local.y(n.lat)) };
    if (kind === 'crossing' && n.tags.crossing === 'traffic_signals') c.signals = true;
    if (n.tags.name && kind === 'bus_stop') c.name = n.tags.name;
    spec.controls.push(c);
  }

  const shape = geometry => {
    const p = [];
    for (const g of geometry) if (g) p.push(round(local.x(g.lon)), round(local.y(g.lat)));
    const n = p.length;
    if (n > 4 && p[0] === p[n - 2] && p[1] === p[n - 1]) p.length = n - 2;  // rings are closed implicitly
    return p;
  };
  const seen = new Set();
  for (const e of elements) {
    const t = e.tags;
    if (!t || (e.type !== 'way' && e.type !== 'relation') || t.highway || seen.has(e.type + e.id)) continue;
    seen.add(e.type + e.id);
    const rings = (e.type === 'way' ? (e.geometry?.length > 3 ? [e.geometry] : []) : outerRings(e)).map(shape).filter(p => p.length >= 6);
    if (t.building && t.building !== 'no') {
      if (t.location === 'underground' || t.building === 'roof') continue;
      const h = metres(t.height || t['building:height']) || (parseFloat(t['building:levels']) || 0) * 3.2;
      for (const pts of rings) spec.buildings.push(h > 0 ? { h: round(Math.min(h, 640)), pts } : { pts });
    } else {
      const kind = t.natural === 'water' || t.waterway ? 'water' : t.leisure === 'park' ? 'park' : t.landuse === 'forest' ? 'wood' : t.landuse ? 'grass' : '';
      if (kind) for (const pts of rings) spec.areas.push({ kind, pts });
    }
  }
  return spec;
}

// Is this one of our files? Returns the reason when it is not.
export function whyNotSpec(s) {
  if (!s || typeof s !== 'object' || s.format !== FORMAT) return 'This is not a saved sandbox map.';
  if (!(s.version <= VERSION)) return 'This map was saved by a newer version of the sandbox.';
  if (!Array.isArray(s.ways) || !s.ways.length) return 'This map has no roads.';
  return '';
}
