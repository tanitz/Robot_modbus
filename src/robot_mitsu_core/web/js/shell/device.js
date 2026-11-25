// shell/device.js - OWNER: UI implementer A.
// Per-DEVICE preferences (docs/WEB.md 2 and 6): the physical scale of this
// screen (--mm, px per millimetre), the theme, whether the on-screen keyboard
// is used, the edge of the screen the jog buttons stand at (jogSide), the cost
// of the 3D view (viewFps, viewAA) and a few view switches. They live in localStorage of THIS browser
// ("rmc.<key>") - never in the core, never in the mock - and the UI works
// without storage (private mode): the value then lasts until the reload.
//
//   prefs.get('mm')            -> current value (number | string | bool)
//   prefs.set('mm', 5.9)       -> validate, apply (CSS variable / attribute), store, notify
//   prefs.subscribe(fn)        -> unsubscribe()
//   prefs.init(urlParams)      -> read URL > storage > default; called once by main.js
export const MM_MIN = 2;
export const MM_MAX = 12;
export const MM_DEFAULT = 3.78;          // the CSS reference pixel, 96 dpi
/** "Fit to the screen" (the default since 2026-11-23): every screen shows the UI in the proportions of the
 *  approved 10.1" panel, 1280 x 800 px at 5.9 px/mm = this many mm. --mm is chosen so that this area fits
 *  the window (the longer side gets the extra room) and follows every resize. */
export const DESIGN_MM = { w: 1280 / 5.9, h: 800 / 5.9 };
/** --mm that fits the design area into a window of w x h CSS px. A portrait window gets the panel turned
 *  upright (800 x 1280 at 5.9 = the one-column layout), not a landscape panel shrunk to its width. */
export function fitMm(w = window.innerWidth, h = window.innerHeight) {
  const [dw, dh] = h > w ? [DESIGN_MM.h, DESIGN_MM.w] : [DESIGN_MM.w, DESIGN_MM.h];
  const k = Math.min(w / dw, h / dh);
  if (!(k > 0)) return MM_DEFAULT;
  return Math.max(MM_MIN, Math.min(MM_MAX, Math.round(k * 1000) / 1000));
}
/** Presets offered by the device-settings dialog (label keys in strings.js). */
export const MM_PRESETS = [
  { id: 'panel', mm: 5.9, label: 'settings.preset_panel' },      // 10.1" 1280x800
  { id: 'desktop', mm: 3.78, label: 'settings.preset_desktop' }, // 96 dpi monitor
];
/** Frame caps of the 3D view offered by the device-settings dialog (frames per second while the robot moves). */
export const VIEW_FPS = [15, 20, 30];
/** The 3D view of each preset: the panel PC is a weak one (a steady 30 fps with antialiasing costs 30-40 % of
 *  a fast laptop core, and a hold button's keepalive timer must never wait for the picture). */
const VIEW_PANEL = { fps: 15, aa: false };
const VIEW_DESKTOP = { fps: 30, aa: true };
const bool = (v) => (v === true || v === 'true' || v === '1' ? true : v === false || v === 'false' || v === '0' ? false : undefined);

const DEFS = {
  // scaleFixed: true = the number in `mm` (a preset, typed, ?mm=), false = fit to the screen (fitMm)
  scaleFixed: { def: false, parse: bool },
  mm: { def: null, parse: (v) => { const n = parseFloat(v); return Number.isFinite(n) && n >= MM_MIN && n <= MM_MAX ? n : undefined; } },
  theme: { def: 'light', parse: (v) => (v === 'light' || v === 'dark' ? v : undefined) },
  osk: { def: true, parse: bool },
  trail: { def: true, parse: (v) => (v === true || v === 'true' ? true : v === false || v === 'false' ? false : undefined) },
  axesWorld: { def: true, parse: (v) => (v === true || v === 'true' ? true : v === false || v === 'false' ? false : undefined) },
  axesTool: { def: true, parse: (v) => (v === true || v === 'true' ? true : v === false || v === 'false' ? false : undefined) },
  tab: { def: '', parse: (v) => (typeof v === 'string' && /^[a-z][a-z0-9_]*$/.test(v) ? v : undefined) },
  // the edge of the screen the held jog buttons (and with them the tabbed panel) stand at
  jogSide: { def: 'right', parse: (v) => (v === 'right' || v === 'left' ? v : undefined) },
  // 3D view: frame cap and antialiasing. null = not chosen on this device: follow the scale preset (viewerQuality)
  viewFps: { def: null, parse: (v) => { const n = parseInt(v, 10); return VIEW_FPS.includes(n) ? n : undefined; } },
  viewAA: { def: null, parse: bool },
};

function readStored(key) { try { return localStorage.getItem(`rmc.${key}`); } catch (e) { return null; } }
function writeStored(key, value) { try { localStorage.setItem(`rmc.${key}`, String(value)); } catch (e) { /* private mode: keep it for this page only */ } }
function removeStored(key) { try { localStorage.removeItem(`rmc.${key}`); } catch (e) { /* private mode */ } }

const values = {};
for (const k of Object.keys(DEFS)) values[k] = DEFS[k].def;
const listeners = new Set();

function apply(key) {
  const root = document.documentElement;
  if (key === 'mm') {
    root.style.setProperty('--mm', `${currentMm()}px`);
  } else if (key === 'theme') {
    root.dataset.theme = values.theme;
  }
}

/** The 3D view settings in force: what was chosen on this device, else the values of the scale preset (the
 *  10.1" panel preset: 15 fps, no antialiasing, pixel ratio 1; everything else: 30 fps, antialiasing, the
 *  screen's pixel ratio up to 2). -> { maxFps, antialias, pixelRatio } */
export function viewerQuality() {
  const preset = Math.abs(currentMm() - MM_PRESETS[0].mm) < 0.005 ? VIEW_PANEL : VIEW_DESKTOP;
  const antialias = values.viewAA === null ? preset.aa : values.viewAA;
  return {
    maxFps: values.viewFps === null ? preset.fps : values.viewFps,
    antialias,
    pixelRatio: antialias ? Math.min((typeof window !== 'undefined' && window.devicePixelRatio) || 1, 2) : 1,
  };
}

/** The scale in force, px per mm: the fixed number, or the fit to this window. */
export function currentMm() {
  if (values.scaleFixed && values.mm !== null) return values.mm;
  return fitMm();
}
/** true when the scale follows the window (no fixed number chosen). */
export function scaleFits() { return !(values.scaleFixed && values.mm !== null); }

export const prefs = {
  get: (key) => values[key],
  /** -> true when the value was accepted. A number for 'mm' fixes the scale; `null` for 'mm' = fit to the
   *  screen again; `null` for 'viewFps' / 'viewAA' = follow the scale preset again. */
  set(key, value) {
    const def = DEFS[key];
    if (!def) return false;
    if (key === 'mm') {
      const fixed = value !== null;
      values.scaleFixed = fixed;
      if (fixed) writeStored('scaleFixed', true); else removeStored('scaleFixed');
    }
    if (def.def === null && value === null) {
      values[key] = null;
      removeStored(key);
    } else {
      const v = def.parse(value);
      if (v === undefined) return false;
      values[key] = v;
      writeStored(key, v);
    }
    apply(key);
    for (const fn of [...listeners]) fn(key, values[key]);
    return true;
  },
  subscribe(fn) { listeners.add(fn); return () => listeners.delete(fn); },
  /** URL parameter > stored value > default (docs/WEB.md 2). A valid URL value is stored. */
  init(params) {
    for (const key of Object.keys(DEFS)) {
      const stored = DEFS[key].parse(readStored(key));
      if (stored !== undefined) values[key] = stored;
    }
    // ?mm=<number> fixes the scale on this device, ?mm=fit returns to the fit
    if (params.get('mm') === 'fit') { values.scaleFixed = false; removeStored('scaleFixed'); }
    const mm = DEFS.mm.parse(params.get('mm'));
    if (mm !== undefined) { values.mm = mm; values.scaleFixed = true; writeStored('mm', mm); writeStored('scaleFixed', true); }
    const theme = DEFS.theme.parse(params.get('theme'));
    if (theme !== undefined) { values.theme = theme; writeStored('theme', theme); }
    const side = DEFS.jogSide.parse(params.get('jogside'));
    if (side !== undefined) { values.jogSide = side; writeStored('jogSide', side); }
    apply('mm');
    apply('theme');
    // fit: a new window size is a new scale - tell everybody who sized something in mm
    let last = currentMm();
    window.addEventListener('resize', () => {
      if (!scaleFits()) return;
      const now = currentMm();
      if (Math.abs(now - last) < 0.001) return;
      last = now;
      apply('mm');
      for (const fn of [...listeners]) fn('mm', now);
    });
  },
};
