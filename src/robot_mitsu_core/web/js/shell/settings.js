// shell/settings.js - OWNER: UI implementer A.
// The device-settings dialog (docs/WEB.md 2 step 2): everything here belongs
// to THIS screen and is stored in its localStorage - nothing is sent to the
// core.
//   * screen scale `--mm` (px per millimetre): FIT TO THE SCREEN (default since
//     2026-11-23: the 10.1" panel's look, bigger or smaller with the window),
//     presets (10.1" panel = 5.9, 96 dpi monitor = 3.78), a number, or CALIBRATE: a bar that must measure
//     100 mm with a real ruler - adjust until it does. Every size of the UI
//     follows at once, so the dialog itself is the preview;
//   * theme, on-screen keyboard on / off;
//   * jog side: the edge of the screen the held jog buttons (and the tabbed
//     panel that holds them) stand at - right (default) or left;
//   * 3D view: switches, and what it may cost - the frame cap while the robot
//     moves and antialiasing. Not chosen here they follow the scale preset
//     (10.1" panel: 15 fps, no antialiasing, pixel ratio 1).
import { html, useEffect, useRef, useState } from '../lib.js';
import { Button, NumberField, Toggle, Section, Row } from '../ui/index.js';
import { prefs, currentMm, scaleFits, viewerQuality, MM_MIN, MM_MAX, MM_PRESETS, VIEW_FPS } from './device.js';

function usePref(key) {
  const [value, setValue] = useState(prefs.get(key));
  useEffect(() => prefs.subscribe((k, v) => { if (k === key) setValue(v); }), [key]);
  return value;
}

/** The measuring bar: its width is `len` millimetres at the scale in force. */
function Ruler({ ctx, mm }) {
  const box = useRef(null);
  const [len, setLen] = useState(100);
  useEffect(() => {
    const fit = () => { if (box.current) setLen(box.current.clientWidth >= 100 * mm ? 100 : 50); };
    fit();
    window.addEventListener('resize', fit);
    return () => window.removeEventListener('resize', fit);
  }, [mm]);
  return html`<div class="shell-ruler-box" ref=${box}>
    <div class="ui-small">${ctx.t('settings.ruler', { len })}</div>
    <div class="shell-ruler" style=${`width:${(len * mm).toFixed(2)}px`}></div>
  </div>`;
}

export function DeviceSettings({ ctx, close }) {
  const { t } = ctx;
  usePref('mm');
  const theme = usePref('theme');
  const osk = usePref('osk');
  const trail = usePref('trail');
  const axesWorld = usePref('axesWorld');
  const axesTool = usePref('axesTool');
  const jogSide = usePref('jogSide');
  usePref('viewFps');
  usePref('viewAA');
  const hello = ctx.useStore((s) => s.hello);
  const mm = currentMm();
  const fits = scaleFits();
  const quality = viewerQuality();
  const setMm = (v) => {
    const next = Math.max(MM_MIN, Math.min(MM_MAX, Math.round(v * 100) / 100));
    if (prefs.set('mm', next)) ctx.store.setIn('ui', { mm: next });
  };
  /** A scale preset is a device preset: the 3D view follows it again (panel: 15 fps, no antialiasing). */
  const setPreset = (p) => { setMm(p.mm); prefs.set('viewFps', null); prefs.set('viewAA', null); };
  const setFit = () => {
    if (prefs.set('mm', null)) ctx.store.setIn('ui', { mm: currentMm() });
    prefs.set('viewFps', null); prefs.set('viewAA', null);
  };
  return html`<div class="ui-dialog__body shell-settings">
    <h3 class="ui-dialog__title">${t('settings.title')}</h3>
    <${Section} title=${t('settings.scale')}>
      <${Row}>
        <${Button} label=${t('settings.preset_fit')} kind=${fits ? 'primary' : ''} onClick=${setFit} />
        ${MM_PRESETS.map((p) => html`<${Button} key=${p.id} label=${t(p.label)} kind=${!fits && Math.abs(mm - p.mm) < 0.005 ? 'primary' : ''}
            onClick=${() => setPreset(p)} />`)}
      <//>
      <${Row}>
        <${Button} label="−" onClick=${() => setMm(mm - 0.05)} disabled=${mm <= MM_MIN} />
        <${NumberField} label=${t('settings.scale_value')} value=${mm} min=${MM_MIN} max=${MM_MAX} decimals=${2} step=${0.05} onChange=${setMm} />
        <${Button} label="+" onClick=${() => setMm(mm + 0.05)} disabled=${mm >= MM_MAX} />
      <//>
      <${Ruler} ctx=${ctx} mm=${mm} />
    <//>
    <${Section} title=${t('settings.theme')}>
      <${Row}>
        <${Button} label=${t('settings.theme_dark')} kind=${theme === 'dark' ? 'primary' : ''} onClick=${() => prefs.set('theme', 'dark')} />
        <${Button} label=${t('settings.theme_light')} kind=${theme === 'light' ? 'primary' : ''} onClick=${() => prefs.set('theme', 'light')} />
        <${Toggle} label=${t('settings.osk')} value=${osk} onChange=${(v) => prefs.set('osk', v)} />
      <//>
    <//>
    <${Section} title=${t('settings.jog_side')}>
      <${Row}>
        <${Button} label=${t('settings.jog_side_left')} kind=${jogSide === 'left' ? 'primary' : ''} onClick=${() => prefs.set('jogSide', 'left')} />
        <${Button} label=${t('settings.jog_side_right')} kind=${jogSide === 'right' ? 'primary' : ''} onClick=${() => prefs.set('jogSide', 'right')} />
        <span class="shell-settings__label">${t('settings.jog_side_hint')}</span>
      <//>
    <//>
    <${Section} title=${t('settings.view')}>
      <${Row}>
        <${Toggle} label=${t('settings.axes_world')} value=${axesWorld} onChange=${(v) => prefs.set('axesWorld', v)} />
        <${Toggle} label=${t('settings.axes_tool')} value=${axesTool} onChange=${(v) => prefs.set('axesTool', v)} />
        <${Toggle} label=${t('settings.trail')} value=${trail} onChange=${(v) => prefs.set('trail', v)} />
      <//>
      <${Row}>
        <span class="shell-settings__label">${t('settings.view_fps')}</span>
        ${VIEW_FPS.map((fps) => html`<${Button} key=${fps} label=${String(fps)} kind=${quality.maxFps === fps ? 'primary' : ''}
            onClick=${() => prefs.set('viewFps', fps)} />`)}
        <${Toggle} label=${t('settings.view_aa')} value=${quality.antialias} onChange=${(v) => prefs.set('viewAA', v)} />
      <//>
    <//>
    <div class="ui-small shell-settings__about">${hello ? t('settings.about', { ui: hello.ui, api: hello.api, core: hello.core }) : t('settings.about_none')}</div>
    <div class="ui-dialog__actions">
      <${Button} label=${t('app.reload_now')} onClick=${() => location.reload()} />
      <${Button} label=${t('settings.close')} kind="primary" onClick=${() => close()} />
    </div>
  </div>`;
}
