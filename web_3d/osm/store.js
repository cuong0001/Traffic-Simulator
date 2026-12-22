// Places already downloaded, kept in this browser so that a second visit needs
// no map server. Everything here may fail (private windows, full disk): then
// there is simply no cache.
const NAME = 'traffic-sandbox', TABLE = 'places', KEEP = 40;

export const keyOf = ({ lat, lon, radius }) => `${lat.toFixed(4)},${lon.toFixed(4)},${Math.round(radius / 10) * 10}`;

const open = () => new Promise((ok, no) => {
  const r = indexedDB.open(NAME, 1);
  r.onupgradeneeded = () => r.result.createObjectStore(TABLE, { keyPath: 'key' });
  r.onsuccess = () => ok(r.result);
  r.onerror = r.onblocked = () => no(r.error);
});
const run = async (mode, work) => {
  const db = await open();
  try {
    return await new Promise((ok, no) => {
      const t = db.transaction(TABLE, mode), out = work(t.objectStore(TABLE));
      t.oncomplete = () => ok(out?.result);
      t.onerror = t.onabort = () => no(t.error);
    });
  } finally { db.close(); }
};

export const recall = (place) => run('readonly', (s) => s.get(keyOf(place))).then((r) => r?.spec ?? null).catch(() => null);
export async function remember(place, spec) {
  try {
    await run('readwrite', (s) => s.put({ key: keyOf(place), at: Date.now(), spec }));
    const all = await run('readonly', (s) => s.getAll());
    if (all.length > KEEP) await run('readwrite', (s) => { for (const o of all.sort((a, b) => b.at - a.at).slice(KEEP)) s.delete(o.key); });
  } catch { /* no cache then */ }
}
