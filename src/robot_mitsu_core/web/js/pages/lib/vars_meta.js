// pages/lib/vars_meta.js - OWNER: UI implementer B2.
// The operator metadata of the program variables D0..D15 (docs/API.md 5.9
// `vars.meta.list` / `vars.meta.set`): name, kind ('value' | 'counter' |
// 'pallet'), target, show_on_run. Shared by the Vars page and the Run page -
// keep the names and the shapes of the exports.
//
//   const vm = useVarsMeta(ctx);      // -> { rev, meta: [16 objects] } | null (not fetched yet)
//   const m = metaOf(vm, 3);          // -> { name, kind, target, show_on_run } (defaults when unknown)
//   const i = runVarIndex(vm);        // -> index of the show_on_run variable, or -1
import { useEffect, useState } from '../../lib.js';

export const VAR_COUNT = 16;
export const VAR_KINDS = ['value', 'counter', 'pallet'];
export const VAR_NAME_MAX = 32;          // characters (code points), after trimming
export const VAR_TARGET_MAX = 32767;

const DEFAULT = Object.freeze({ name: '', kind: 'value', target: 0, show_on_run: false });

function normalize(m) {
  const o = m && typeof m === 'object' ? m : {};
  return {
    name: typeof o.name === 'string' ? o.name : '',
    kind: VAR_KINDS.includes(o.kind) ? o.kind : 'value',
    target: Number.isInteger(o.target) ? o.target : 0,
    show_on_run: o.show_on_run === true,
  };
}

/** The metadata of D{i}, always a complete object. `meta` may be the result
 *  of useVarsMeta() ({rev, meta}), the plain list, or null / undefined. */
export function metaOf(meta, i) {
  const list = Array.isArray(meta) ? meta : (meta && Array.isArray(meta.meta) ? meta.meta : null);
  return list && list[i] ? normalize(list[i]) : { ...DEFAULT };
}

/** Index of the variable the Run page shows (show_on_run), -1 when none. */
export function runVarIndex(meta) {
  for (let i = 0; i < VAR_COUNT; i += 1) if (metaOf(meta, i).show_on_run) return i;
  return -1;
}

/** The core's name rule (store/variable_meta_store.hpp normalizeVarName), checked before sending.
 *  -> { name } with the trimmed name, or { problem: strings key }. */
export function varNameCheck(raw) {
  const s = String(raw ?? '').replace(/^[ \t\r\n]+|[ \t\r\n]+$/g, '');
  // eslint-disable-next-line no-control-regex
  if (/[\u0000-\u001f\u007f-\u009f]/.test(s)) return { problem: 'page.vars.name_control' };
  if ([...s].length > VAR_NAME_MAX) return { problem: 'page.vars.name_long' };
  return { name: s };
}

/** Fetch `vars.meta.list` on mount, whenever state.vars_meta_rev changes and
 *  whenever the connection (re)opens (`hello`). Silent on failure (the
 *  previous result is kept). -> { rev, meta: [16 complete objects] } | null. */
export function useVarsMeta(ctx) {
  const rev = ctx.useStore((s) => (s.state && Number.isInteger(s.state.vars_meta_rev) ? s.state.vars_meta_rev : null));
  const [data, setData] = useState(null);
  const [hellos, setHellos] = useState(0);
  useEffect(() => ctx.api.on('hello', () => setHellos((n) => n + 1)), []);
  useEffect(() => {
    let current = true;                // a newer fetch or the unmount supersedes this one
    // a core without the metadata (no vars_meta_rev in its state frames) is never asked: no refused command
    if (rev === null) return () => { current = false; };
    ctx.api.command('vars.meta.list', {})
      .then((d) => {
        if (!current || !d || !Array.isArray(d.meta)) return;
        const meta = Array.from({ length: VAR_COUNT }, (_, i) => normalize(d.meta[i]));
        setData({ rev: Number.isInteger(d.rev) ? d.rev : 0, meta });
      })
      .catch(() => { /* silent: not connected yet, stale frames, an old core - the next rev / hello fetches again */ });
    return () => { current = false; };
  }, [rev, hellos]);
  return data;
}
