// Makes a bundled map: node tools/osm_preset.mjs <id> <lat> <lon> <radius> <name> [saved overpass reply]
// Uses the same conversion as the picker. Needs a connection unless a saved reply is given.
import fs from 'node:fs';
import { toSpec } from '../web_3d/osm/spec.js';
import { download } from '../web_3d/osm/overpass.js';

const [id, lat, lon, radius, name, file] = process.argv.slice(2);
if (!name) throw new Error('usage: osm_preset.mjs <id> <lat> <lon> <radius> <name> [reply.json]');
const place = { lat: +lat, lon: +lon, radius: +radius, name };
const raw = file ? JSON.parse(fs.readFileSync(file, 'utf8')) : await download(place, { onStep: s => console.log(s) });
const spec = toSpec(raw, place);
// Newlines between elements keep diffs readable without wasting space on indentation.
const text = JSON.stringify(spec).replace(/\},\{/g, '},\n{');
fs.writeFileSync(new URL(`../data/osm/${id}.json`, import.meta.url), text + '\n');
console.log(id, spec.drive, 'ways', spec.ways.length, 'controls', spec.controls.length, 'buildings', spec.buildings.length, 'areas', spec.areas.length, (text.length / 1024).toFixed(0) + ' KB');
