// pages/points.js - OWNER: UI implementer B2.
// The points page - the old GUI's "Global Points" tab on docs/API.md 5.7 / 5.8:
// the list of taught points with joints and pose, Teach (current pose under a
// new name), Update (re-teach the selected point), Rename, Delete, Go to
// (joint move to the point, after a confirmation, at the action bar's speed)
// and the die-centre pivot calibration (lib/b2_points_calib.js).
// Layout (the approved pendant draft): [the point table - or the 3D view |
// a toggle, a pick list and the read-out of the selected point | Go to (large),
// Update (= teach the current pose into it, amber) and the other actions in
// pairs]. A narrow box puts the two side columns below the list.
// The selected point is shown as the preview robot and highlighted in the 3D
// view. View state lives in the store (ui.points_sel, ui.points_calib) so that
// leaving the tab to jog loses nothing.
import { html, useMemo } from '../lib.js';
import { canSend } from '../store.js';
import { send, fix, signed, pointNameProblem, useBoxMm, useViewerPreview } from './lib/b2_common.js';
import { CalibView } from './lib/b2_points_calib.js';

// the page is three columns [list | pick + read-out | go to / teach] from this width of its box (mm) on
const WIDE_FROM_MM = 150;

const isVec = (v, n) => Array.isArray(v) && v.length === n && v.every((x) => typeof x === 'number' && Number.isFinite(x));

function PointsList({ ctx }) {
  const { Button, Table } = ctx.ui;
  const t = ctx.t;
  const points = ctx.useStore((s) => s.points.points);
  const selName = ctx.useStore((s) => s.ui.points_sel || '');
  const speed = ctx.useStore((s) => s.ui.speedPct);
  const steps = ctx.useStore((s) => (s.program ? s.program.steps : null));
  const events = ctx.useStore((s) => s.events);
  const can = ctx.useStore((s) => ({
    teach: canSend(s, 'points.teach'), rename: canSend(s, 'points.rename'), del: canSend(s, 'points.delete'),
    go: canSend(s, 'move.point'), calib: canSend(s, 'calib.get'),
    pose: !!(s.state && s.state.joints.valid && s.state.tcp.valid),
  }));
  const job = ctx.useStore((s) => {
    const j = s.state ? s.state.job : null;
    return j ? { active: j.active, kind: j.kind, text: j.text } : null;
  });
  const tbox = useBoxMm(ctx);         // the table frame: how wide the Name column may be
  const box = useBoxMm(ctx);          // the page: three columns when wide, the two side columns below the list when narrow
  // the tool position now (the draft's NOW line and the distance to the selected point); a string, so that
  // the page re-renders only when it changes by 0.1 mm
  const nowKey = ctx.useStore((s) => (s.state && s.state.tcp && s.state.tcp.valid && isVec(s.state.tcp.pos_mm, 3)
    ? s.state.tcp.pos_mm.map((v) => v.toFixed(1)).join(',') : ''));
  const now = nowKey ? nowKey.split(',').map(Number) : null;
  const selected = points.find((p) => p.name === selName) || null;
  const select = (name) => ctx.store.setIn('ui', { points_sel: name });
  useViewerPreview(ctx, selected && isVec(selected.joints_deg, 6) ? selected.joints_deg : null, selected ? selected.name : null);

  const usedBy = (name) => (steps ? steps.filter((s) => s.point_ref === name).length : 0);
  // overwriting a calibrated die centre with Teach makes it an ordinary point: say so (as Update does)
  const askOverwrite = (name) => {
    const old = ctx.store.get().points.points.find((p) => p.name === name);
    return ctx.dialog.confirm({ title: t('page.points.overwrite_title'),
                                text: t(old && old.kind === 'die' ? 'page.points.overwrite_text_die' : 'page.points.overwrite_text', { name }),
                                okLabel: t('page.points.overwrite'), danger: true });
  };
  const teach = async () => {
    const typed = await ctx.keyboard.text({ title: t('page.points.teach_name'), value: '', maxLength: 200 });
    if (typed === null) return;
    const name = typed.trim();
    const problem = pointNameProblem(name);
    if (problem) { ctx.toast.error(t(problem)); return; }
    let overwrite = false;
    if (ctx.store.get().points.points.some((p) => p.name === name)) {
      if (!(await askOverwrite(name))) return;
      overwrite = true;
    }
    let r = await send(ctx, 'points.teach', overwrite ? { name, overwrite: true } : { name }, { expect: ['exists'] });
    if (!r.ok && r.code === 'exists') {                    // taught by someone else meanwhile
      if (!(await askOverwrite(name))) return;
      r = await send(ctx, 'points.teach', { name, overwrite: true });
    }
    if (r.ok) { select(name); ctx.toast.info(t('page.points.taught', { name })); }
  };
  const update = async () => {
    if (!selected) return;
    const name = selected.name;
    const yes = await ctx.dialog.confirm({
      title: t('page.points.update_title'),
      text: selected.kind === 'die' ? t('page.points.update_text_die', { name }) : t('page.points.update_text', { name }),
      okLabel: t('page.points.update'), danger: true });
    if (!yes) return;
    const r = await send(ctx, 'points.teach', { name, overwrite: true });
    if (r.ok) ctx.toast.info(t('page.points.updated', { name }));
  };
  const rename = async () => {
    if (!selected) return;
    const name = selected.name;
    const typed = await ctx.keyboard.text({ title: t('page.points.rename_name', { name }), value: name, maxLength: 200 });
    if (typed === null) return;
    const next = typed.trim();
    if (next === name) return;
    const problem = pointNameProblem(next);
    if (problem) { ctx.toast.error(t(problem)); return; }
    const r = await send(ctx, 'points.rename', { name, new_name: next });
    if (!r.ok) return;
    select(next);
    const refs = Number.isInteger(r.data.renamed_refs) ? r.data.renamed_refs : 0;
    ctx.toast.info(refs ? t('page.points.renamed_refs', { name, next, n: refs }) : t('page.points.renamed', { name, next }), 6000);
  };
  const remove = async () => {
    if (!selected) return;
    const name = selected.name;
    const used = usedBy(name);
    const yes = await ctx.dialog.confirm({
      title: t('page.points.delete_title'),
      text: used ? t('page.points.delete_text_used', { name, n: used }) : t('page.points.delete_text', { name }),
      okLabel: t('page.points.delete'), danger: true });
    if (!yes) return;
    const r = await send(ctx, 'points.delete', { name });
    if (!r.ok) return;
    select('');
    const still = Number.isInteger(r.data.used_by) ? r.data.used_by : 0;
    if (still) ctx.toast.warn(t('page.points.deleted_used', { name, n: still }));
    else ctx.toast.info(t('page.points.deleted', { name }));
  };
  const goTo = async () => {
    if (!selected) return;
    const name = selected.name;
    if (!isVec(selected.joints_deg, 6)) return;
    const target = selected.joints_deg.slice();
    const pct = Math.min(100, Math.max(1, Math.round(ctx.store.get().ui.speedPct) || 1));
    // the question shows WHERE the robot will go: the joints of the point (a die-centre point holds
    // the joints of its last touch pose - its position is the computed centre, not the place the tip ends)
    const labels = (ctx.store.get().hello && ctx.store.get().hello.robot && ctx.store.get().hello.robot.labels) || [];
    const joints = target.map((v, i) => t('page.points.goto_joint', { joint: labels[i] || `J${i + 1}`, value: signed(v, 1) })).join(t('page.points.goto_joint_sep'));
    const pose = selected.kind === 'die' ? t('page.points.goto_pose_die')
      : isVec(selected.pos_mm, 3) ? t('page.points.goto_pose', { x: fix(selected.pos_mm[0], 0), y: fix(selected.pos_mm[1], 0), z: fix(selected.pos_mm[2], 0) })
                                  : '';
    // `danger`: the focus starts on Cancel - a stray Enter must not start a motion
    const yes = await ctx.dialog.confirm({ title: t('page.points.goto_title'),
                                           text: t('page.points.goto_text', { name, speed: pct, joints, pose }),
                                           okLabel: t('page.points.goto'), danger: true });
    if (!yes) return;
    // the point may have been re-taught or removed while the question was open: then the robot would
    // go somewhere else than the question said
    const s = ctx.store.get();
    const nowPoint = s.points.points.find((p) => p.name === name);
    if (!nowPoint || !isVec(nowPoint.joints_deg, 6) || nowPoint.joints_deg.some((v, i) => v !== target[i])) {
      ctx.toast.warn(t('page.points.goto_changed', { name }));
      return;
    }
    // the state may have changed too: the core checks again
    await send(ctx, 'move.point', { name, speed_pct: pct });
  };

  // result of the last go-to (event job_done), shown in the status line
  const lastGo = useMemo(() => {
    for (let i = events.length - 1; i >= 0; i -= 1) {
      const e = events[i];
      if (e.code === 'job_done' && e.data && e.data.kind === 'move.point') return { ok: !!e.data.ok, text: e.data.text || e.text || '' };
    }
    return null;
  }, [events]);
  let status = '';
  let statusKind = '';
  if (job && job.active && job.kind === 'move.point') { status = job.text || t('page.points.moving'); statusKind = 'run'; }
  else if (lastGo) { status = t('page.points.goto_result', { text: lastGo.text }); statusKind = lastGo.ok ? 'ok' : 'error'; }
  else if (!points.length) status = t('page.points.empty');
  else if (selected) status = t('page.points.speed_note', { speed: Math.round(speed) });
  else status = t('page.points.pick');

  // the Name column is the one that gives way (measured: the joints, the pose, the cell paddings and the
  // scroll bar take 101 mm with the draft's 2 mm cell padding): a long name is cut with an ellipsis instead of pushing the pose out.
  // (No row-number column: a row's text starts with the point name - b2_selftest.js finds rows by it.)
  const nameCap = `max-width: calc(${Math.max(14, Math.min(40, (tbox.w > 0 ? tbox.w : 124) - 101))} * var(--mm))`;
  const columns = [
    { key: 'name', label: t('page.points.col_name'), render: (p) => html`<span class=${`pg-points-name${p.kind === 'die' ? ' pg-points-name--die' : ''}`}
        style=${nameCap} title=${p.kind === 'die' ? t('page.points.die_tip_name', { name: p.name }) : p.name}>${p.kind === 'die' ? t('page.points.die_name', { name: p.name }) : p.name}</span>` },
    { key: 'joints', label: t('page.points.col_joints'), render: (p) => html`<span class="pg-points-num">${isVec(p.joints_deg, 6)
        ? p.joints_deg.map((v) => signed(v, 1)).join('  ') : ''}</span>` },
    { key: 'pose', label: t('page.points.col_pose'), render: (p) => html`<span class="pg-points-num">${isVec(p.pos_mm, 3) && isVec(p.rpy_deg, 3)
        ? t('page.points.pose', { x: fix(p.pos_mm[0], 0), y: fix(p.pos_mm[1], 0), z: fix(p.pos_mm[2], 0),
                                  rx: fix(p.rpy_deg[0], 0), ry: fix(p.rpy_deg[1], 0), rz: fix(p.rpy_deg[2], 0) }) : ''}</span>` },
  ];
  const view3d = ctx.useStore((s) => !!s.ui.points_view3d);
  const toggle3d = () => ctx.store.setIn('ui', { points_view3d: !view3d });
  const selName3d = selected ? (selected.kind === 'die' ? t('page.points.die_name', { name: selected.name }) : selected.name) : '';
  const wide = box.w <= 0 || box.w >= WIDE_FROM_MM;

  // the read-out of the selected point (draft: SELECTED / dist / used in / NOW)
  const used = selected ? usedBy(selected.name) : 0;
  const dist = selected && now && isVec(selected.pos_mm, 3)
    ? Math.hypot(selected.pos_mm[0] - now[0], selected.pos_mm[1] - now[1], selected.pos_mm[2] - now[2]) : null;
  const info = html`<div class="ui-panel pg-points-info">
    <div class="pg-points-info-head" title=${selected ? selected.name : ''}>${selected ? t('page.points.sel_head', { name: selName3d }) : t('page.points.sel_none')}</div>
    ${selected && isVec(selected.pos_mm, 3) ? html`<div class="pg-points-info-mono">${t('page.points.xyz', { x: fix(selected.pos_mm[0], 1), y: fix(selected.pos_mm[1], 1), z: fix(selected.pos_mm[2], 1) })}</div>` : null}
    ${dist !== null ? html`<div class="pg-points-info-mono">${t('page.points.sel_dist', { d: fix(dist, 1) })}</div>` : null}
    ${selected ? html`<div class="pg-points-info-line">${used ? t('page.points.sel_used', { n: used }) : t('page.points.sel_unused')}</div>` : null}
    ${now ? html`<div class="pg-points-info-mono pg-points-info-now">${t('page.points.sel_now', { x: fix(now[0], 1), y: fix(now[1], 1), z: fix(now[2], 1) })}</div>` : null}
    <div class=${`pg-points-status${statusKind ? ` pg-points-status--${statusKind}` : ''}`} title=${status}>${status}</div>
  </div>`;

  return html`<div class="pg-points-root ui-scroll" ref=${box.ref}>
    <div class=${`pg-points-page${wide ? '' : ' pg-points-page--narrow'}`}>
      ${view3d
        ? html`<div class="ui-panel pg-points-main pg-points-main--3d">
            <div class="ui-panel__head pg-points-view-head"><span class="pg-points-view-title">${selected ? t('page.points.view_head', { name: selName3d }) : t('page.points.view_head_none')}</span></div>
            <${ctx.ui.ViewSlot} className="pg-points-view" />
          </div>`
        : html`<div class="pg-points-main pg-points-table" ref=${tbox.ref}>
            <${Table} columns=${columns} rows=${points} rowKey="name" selected=${selected ? [selected.name] : []}
                onSelect=${(keys) => select(keys.length ? keys[keys.length - 1] : '')} />
          </div>`}
      <div class="pg-points-center">
        <div class="pg-points-toggle">
          <${Button} label=${view3d ? t('page.points.view_table') : t('page.points.view_3d')} onClick=${toggle3d} />
        </div>
        <div class="pg-points-pick ui-scroll">
          ${points.map((p) => html`<${Button} key=${p.name} kind=${selected && p.name === selected.name ? 'primary' : ''}
              title=${p.name} onClick=${() => select(p.name)}><span class="pg-points-pick-name">${p.kind === 'die' ? t('page.points.die_name', { name: p.name }) : p.name}</span></${Button}>`)}
        </div>
        ${info}
      </div>
      <div class="pg-points-side">
        <div class="pg-points-goto">
          <${Button} label=${t('page.points.goto')} title=${t('page.points.goto_tip')} disabled=${!can.go || !selected} onClick=${goTo} />
        </div>
        <div class="pg-points-update">
          <${Button} title=${t('page.points.update_tip')} kind="primary" disabled=${!can.teach || !can.pose || !selected} onClick=${update}>
            <span class="pg-points-btn-main">${t('page.points.update')}</span><span class="pg-points-btn-sub">${t('page.points.update_sub')}</span>
          </${Button}>
        </div>
        <div class="pg-points-pair">
          <${Button} label=${t('page.points.teach')} title=${t('page.points.teach_tip')} disabled=${!can.teach || !can.pose} onClick=${teach} />
          <${Button} label=${t('page.points.rename')} title=${t('page.points.rename_tip')} disabled=${!can.rename || !selected} onClick=${rename} />
        </div>
        <div class="pg-points-pair">
          <${Button} label=${t('page.points.calib')} title=${t('page.points.calib_tip')} disabled=${!can.calib}
              onClick=${() => ctx.store.setIn('ui', { points_calib: true })} />
          <${Button} label=${t('page.points.delete')} kind="danger" title=${t('page.points.delete_tip')} disabled=${!can.del || !selected} onClick=${remove} />
        </div>
      </div>
    </div>
  </div>`;
}

function PointsPage({ ctx }) {
  const calib = ctx.useStore((s) => !!s.ui.points_calib);
  return calib ? html`<${CalibView} ctx=${ctx} onClose=${() => ctx.store.setIn('ui', { points_calib: false })} />`
               : html`<${PointsList} ctx=${ctx} />`;
}

export default {
  id: 'points',
  title: 'page.points.title',
  order: 40,
  minRole: 'viewer',
  dock: 'panel',
  monitor: false,
  component: PointsPage,
};
