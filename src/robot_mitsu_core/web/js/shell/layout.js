// shell/layout.js - OWNER: UI implementer A.
// The four layouts of ARCHITECTURE 8 / docs/WEB.md 6, by the width of the
// window in MILLIMETRES of the scale in force (2026-11-23; was CSS px). The
// thresholds are the old px ones at the 10.1" panel's 5.9 px/mm, so the panel
// is unchanged - and with "fit to the screen" (shell/device.js) every window
// of the panel's proportions shows the panel's layout, only bigger or smaller.
// The CSS follows `data-layout` on <html> and #app (no px media queries).
//   >= 1600 px @5.9 (271 mm)  'three'    program | 3D | tabbed panel
//   >= 1000 px @5.9 (169 mm)  'two'      3D | tabbed panel             (the 1280x800 panel)
//   >=  600 px @5.9 (102 mm)  'one'      3D on top, tabs below; action bar in two rows
//   <   600 px @5.9           'monitor'  status, read-only pages, STOP; no motion controls
import { currentMm, prefs } from './device.js';

const PANEL_MM = 5.9;
const STEPS = [['three', 1600 / PANEL_MM], ['two', 1000 / PANEL_MM], ['one', 600 / PANEL_MM]];

export function currentLayout() {
  const wMm = window.innerWidth / currentMm();
  for (const [name, min] of STEPS) if (wMm >= min - 1e-6) return name;
  return 'monitor';
}

/** Call fn(layout) now and whenever the layout changes (window size or scale). -> stop(). */
export function watchLayout(fn) {
  let last = null;
  const check = () => {
    const now = currentLayout();
    if (now !== last) { last = now; fn(now); }
  };
  window.addEventListener('resize', check);
  const unsub = prefs.subscribe((key) => { if (key === 'mm' || key === 'scaleFixed') check(); });
  check();
  return () => {
    window.removeEventListener('resize', check);
    unsub();
  };
}
