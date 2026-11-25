// pages/lib/b2_points_calib.js - OWNER: UI implementer B2.
// The die-centre (pivot) calibration view of the points page - the old GUI's
// modeless "Die centre calibration" dialog. The session lives in the core
// (docs/API.md 5.8), so the operator can leave this tab to jog and come back:
// touch the SAME physical point with a pointer tip in 3-4 different tool
// orientations (re-orient with J4 / J5, not only J6), add a sample each time,
// then save the computed centre as a point of kind "die".
//   degenerate (rank < 6 or spread < 15 deg)  -> saving is blocked
//   low quality (rms > 1.5 mm)                -> saving asks first
import { html, useEffect, useState } from '../../lib.js';
import { canSend } from '../../store.js';
import { send, fix, pointNameProblem } from './b2_common.js';

const SPREAD_MIN_DEG = 15;

function Diagram() {
  // one touch point, the pointer in three orientations (decorative)
  return html`<svg class="pg-points-diagram" viewBox="0 0 120 80" aria-hidden="true" focusable="false">
    <rect class="pg-points-diagram-die" x="40" y="62" width="40" height="12" rx="2" />
    <line class="pg-points-diagram-tool" x1="60" y1="60" x2="22" y2="14" />
    <line class="pg-points-diagram-tool" x1="60" y1="60" x2="60" y2="6" />
    <line class="pg-points-diagram-tool" x1="60" y1="60" x2="98" y2="14" />
    <circle class="pg-points-diagram-flange" cx="22" cy="14" r="5" />
    <circle class="pg-points-diagram-flange" cx="60" cy="6" r="5" />
    <circle class="pg-points-diagram-flange" cx="98" cy="14" r="5" />
    <circle class="pg-points-diagram-tip" cx="60" cy="60" r="4" />
  </svg>`;
}

/** CalibView({ ctx, onClose }) - shown instead of the point list while
 *  ui.points_calib is set. */
export function CalibView({ ctx, onClose }) {
  const { Button, Table } = ctx.ui;
  const t = ctx.t;
  const calibRev = ctx.useStore((s) => (s.state ? s.state.calib_rev : -1));
  const connected = ctx.useStore((s) => s.conn.status === 'open');
  const can = ctx.useStore((s) => ({ add: canSend(s, 'calib.add_sample'), pop: canSend(s, 'calib.remove_last'),
                                     clear: canSend(s, 'calib.clear'), save: canSend(s, 'calib.save'),
                                     pose: !!(s.state && s.state.joints.valid && s.state.tcp.valid) }));
  const [session, setSession] = useState(null);
  const [error, setError] = useState('');
  const [busy, setBusy] = useState(false);

  useEffect(() => {
    if (!connected) return undefined;
    let gone = false;
    send(ctx, 'calib.get', {}, { silent: true }).then((r) => {
      if (gone) return;
      if (r.ok) { setSession(r.data); setError(''); } else setError(r.text);
    });
    return () => { gone = true; };
  }, [calibRev, connected]);

  const change = async (cmd) => {
    if (busy) return;
    setBusy(true);
    try {
      const r = await send(ctx, cmd, {});
      if (r.ok && Array.isArray(r.data.samples)) setSession(r.data);
    } finally { setBusy(false); }
  };
  const clear = async () => {
    const yes = await ctx.dialog.confirm({ title: t('page.points.calib_clear_title'), text: t('page.points.calib_clear_text'),
                                           okLabel: t('page.points.calib_clear'), danger: true });
    if (yes) await change('calib.clear');
  };

  const samples = session && Array.isArray(session.samples) ? session.samples : [];
  const min = session && Number.isInteger(session.min_samples) ? session.min_samples : 3;
  const sol = session ? session.solution : null;
  const n = samples.length;

  const save = async () => {
    if (busy || !sol || sol.degenerate) return;
    let acceptLow = false;
    if (sol.low_quality) {
      acceptLow = await ctx.dialog.confirm({ title: t('page.points.calib_low_title'),
                                             text: t('page.points.calib_low_text', { rms: fix(sol.rms_mm, 1) }),
                                             okLabel: t('page.points.calib_save_anyway'), danger: true });
      if (!acceptLow) return;
    }
    const typed = await ctx.keyboard.text({ title: t('page.points.calib_name'), value: '', maxLength: 200 });
    if (typed === null) return;
    const name = typed.trim();
    const problem = pointNameProblem(name);
    if (problem) { ctx.toast.error(t(problem)); return; }
    const askOverwrite = () => ctx.dialog.confirm({ title: t('page.points.overwrite_title'), text: t('page.points.overwrite_text', { name }),
                                                    okLabel: t('page.points.overwrite'), danger: true });
    let overwrite = false;
    if (ctx.store.get().points.points.some((p) => p.name === name)) {
      if (!(await askOverwrite())) return;
      overwrite = true;
    }
    const args = () => ({ name, ...(overwrite ? { overwrite: true } : {}), ...(acceptLow ? { accept_low_quality: true } : {}) });
    setBusy(true);
    try {
      let r = await send(ctx, 'calib.save', args(), { expect: ['exists'] });
      if (!r.ok && r.code === 'exists') {
        if (!(await askOverwrite())) return;
        overwrite = true;
        r = await send(ctx, 'calib.save', args());
      }
      if (r.ok) ctx.toast.info(t('page.points.calib_saved', { name, rms: fix(r.data.rms_mm, 2) }));
    } finally { setBusy(false); }
  };

  let diag = '';
  let diagKind = '';
  if (!session) diag = error || t('page.points.calib_loading');
  else if (n < 2) diag = t('page.points.calib_need', { n, min });
  else if (session.spread_ok) diag = t('page.points.calib_spread_ok', { n, deg: fix(session.spread_deg, 0) });
  else { diag = t('page.points.calib_spread_low', { n, deg: fix(session.spread_deg, 0), min: SPREAD_MIN_DEG }); diagKind = 'warn'; }

  const rows = samples.map((s, i) => ({ i, pos: s.pos_mm, rpy: s.rpy_deg, res: sol && Array.isArray(sol.residuals_mm) ? sol.residuals_mm[i] : undefined }));
  const v3 = (v, d) => (Array.isArray(v) ? v.map((x) => fix(x, d)) : ['—', '—', '—']);
  return html`<div class="pg-points-root ui-scroll">
    <div class="pg-points-calib">
      <div class="pg-points-calib-head">
        <span class="pg-points-calib-title">${t('page.points.calib_title')}</span>
        <${Button} label=${t('page.points.calib_back')} title=${t('page.points.calib_back_tip')} onClick=${onClose} />
      </div>
      <div class="pg-points-buttons">
        <${Button} label=${t('page.points.calib_add')} title=${t('page.points.calib_add_tip')} kind="primary"
            disabled=${!can.add || !can.pose || busy} onClick=${() => change('calib.add_sample')} />
        <${Button} label=${t('page.points.calib_pop')} disabled=${!can.pop || !n || busy} onClick=${() => change('calib.remove_last')} />
        <${Button} label=${t('page.points.calib_clear')} disabled=${!can.clear || !n || busy} onClick=${clear} />
        <${Button} label=${t('page.points.calib_save')} title=${t('page.points.calib_save_tip')}
            disabled=${!can.save || !sol || !!sol.degenerate || busy} onClick=${save} />
      </div>
      <div class="pg-points-calib-main">
        <div class="pg-points-calib-how">
          <${Diagram} />
          <ol class="pg-points-calib-steps">
            <li class="pg-points-calib-step">${t('page.points.calib_step1')}</li>
            <li class="pg-points-calib-step">${t('page.points.calib_step2')}</li>
            <li class="pg-points-calib-step">${t('page.points.calib_step3')}</li>
            <li class="pg-points-calib-step">${t('page.points.calib_step4')}</li>
          </ol>
        </div>
        <div class="pg-points-calib-work">
          <div class="pg-points-calib-table">
            <${Table} rows=${rows} rowKey="i" columns=${[
              { key: 'i', label: t('page.points.col_no'), align: 'right', render: (r) => r.i + 1 },
              { key: 'pos', label: t('page.points.calib_col_pos'), render: (r) => { const p = v3(r.pos, 1); return t('page.points.xyz', { x: p[0], y: p[1], z: p[2] }); } },
              { key: 'rpy', label: t('page.points.calib_col_rpy'), render: (r) => { const p = v3(r.rpy, 0); return t('page.points.rpy', { rx: p[0], ry: p[1], rz: p[2] }); } },
              { key: 'res', label: t('page.points.calib_col_err'), align: 'right', render: (r) => (r.res === undefined ? '' : fix(r.res, 2)) },
            ]} />
          </div>
          <div class=${`pg-points-calib-diag${diagKind ? ` pg-points-calib-diag--${diagKind}` : ''}`}>${diag}</div>
          ${sol ? html`<div class="pg-points-calib-result">
            <div class="pg-points-calib-line">${t('page.points.calib_centre', (() => { const p = v3(sol.centre_mm, 1); return { x: p[0], y: p[1], z: p[2] }; })())}</div>
            <div class="pg-points-calib-line">${t('page.points.calib_tip_offset', (() => { const p = v3(sol.tip_offset_mm, 1); return { x: p[0], y: p[1], z: p[2], len: fix(sol.tip_offset_len_mm, 1) }; })())}</div>
            <div class="pg-points-calib-line">${t('page.points.calib_rms', { rms: fix(sol.rms_mm, 2) })}</div>
            ${sol.degenerate ? html`<div class="pg-points-calib-diag pg-points-calib-diag--error">${t('page.points.calib_degenerate',
                { deg: fix(session.spread_deg, 0), min: SPREAD_MIN_DEG })}</div>` : null}
            ${!sol.degenerate && sol.low_quality ? html`<div class="pg-points-calib-diag pg-points-calib-diag--warn">${t('page.points.calib_low',
                { rms: fix(sol.rms_mm, 1) })}</div>` : null}
          </div>` : null}
        </div>
      </div>
    </div>
  </div>`;
}
