// pages/teach.js - the TEACH page (2026-11-21, "teach pendant" layout, design 4 of the user's choice;
// 2026-11-22 restyled to the approved pendant draft: program panel, mono step rows, read-out bar).
// Jog and program editing on ONE screen, so that teaching is: jog the arm -> TEACH -> the next step.
//
//   [ program panel: file row, step table (or 3D) + read-out bar | teach tools | jog: mode + pad at the screen edge ]
//
// Nothing here is new behaviour: the step table and every edit come from the program page's
// useProgramEditor (same revision handling, same questions), the pads from the jog page (same
// HoldButton / TapHoldButton deadman). The jog side (ui.jogSide) mirrors the page for the other hand:
// the held buttons always stand at the screen edge, "-" left of "+". The pad's own read-out column is
// hidden here (css) - the joint and tool values stand in the read-out bar under the program, as in the draft.
import { html } from '../lib.js';
import { canJog } from '../store.js';
import { useProgramEditor } from './program.js';
import { CartPad, JointPad, SpeedControl, useCartJog } from './jog.js';
import { Segmented, Why } from './lib/b1_common.js';

const VIEWS = ['list', 'split', 'full'];
const MODES = ['joint', 'world', 'tool'];

/** The jog mode of this page: joint, or Cartesian in the world / tool frame (ui.cartFrame, shared with the
 *  jog page). */
function modeOf(s) {
  if (s.ui.teach_jog !== 'cart') return 'joint';
  return s.ui.cartFrame === 'tool' ? 'tool' : 'world';
}

function JogColumn({ ctx, mode }) {
  const { t } = ctx;
  const setMode = (m) => ctx.store.setIn('ui', m === 'joint' ? { teach_jog: 'joint' } : { teach_jog: 'cart', cartFrame: m });
  return html`<div class="pg-teach-pad">
    <${Segmented} cls="pg-teach-modes" value=${mode} onChange=${setMode}
                  options=${MODES.map((m) => ({ value: m, label: t(`page.teach.mode.${m}`) }))} />
    ${mode === 'joint' ? html`<${JointPad} ctx=${ctx} />` : html`<${CartJogPad} ctx=${ctx} />`}
  </div>`;
}

function CartJogPad({ ctx }) {
  const jog = useCartJog(ctx);
  return html`<${CartPad} ctx=${ctx} jog=${jog} />`;
}

/** Speed of the hand motion: % for joint jog, mm/s and the tap step for a Cartesian one. */
function SpeedRow({ ctx, mode }) {
  const { t, ui } = ctx;
  const lim = ctx.useStore((s) => (s.hello ? s.hello.limits : null));
  const cart = ctx.useStore((s) => ({ speed: Number(s.ui.cartSpeedMms) || 0, step: s.ui.cartStepMm }));
  if (mode === 'joint' || !lim) return html`<${SpeedControl} ctx=${ctx} />`;
  const steps = lim.cart_steps_mm.filter((v) => v >= 1);
  return html`<div class="pg-teach-cart">
    <${ui.NumberField} label=${t('page.jog.cart_speed')} value=${cart.speed} min=${lim.cart_speed_mms[0]} max=${lim.cart_speed_mms[1]}
                       decimals=${0} unit=${t('page.b1.unit.mms')} onChange=${(v) => ctx.store.setIn('ui', { cartSpeedMms: v })} />
    <div class="pg-teach-steps" title=${t('page.teach.step_tip')}>
      <span class="pg-teach-label">${t('page.teach.tap_step')}</span>
      <${Segmented} cls="pg-teach-seg" value=${steps.includes(cart.step) ? cart.step : steps[0]}
                    onChange=${(v) => ctx.store.setIn('ui', { cartStepMm: v })}
                    options=${steps.map((v) => ({ value: v, label: t('page.teach.mm', { v }) }))} />
    </div>
  </div>`;
}

const fix = (v, d) => (Number.isFinite(v) ? v.toFixed(d) : '');

/** The read-out bar under the program (draft: "J 11.40 7.06 ..." | "X ... Y ... Z ... R ..."), mono. A joint near
 *  its limit keeps the jog page's zone colour. Primitives only, so that the shallow compare of useStore holds. */
function ReadOut({ ctx }) {
  const { t } = ctx;
  const r = ctx.useStore((s) => {
    const j = s.state ? s.state.joints : null;
    const p = s.state ? s.state.tcp : null;
    const jOk = !!(j && j.valid && Array.isArray(j.deg));
    const pOk = !!(p && p.valid && Array.isArray(p.pos_mm) && Array.isArray(p.rpy_deg));
    return { j: jOk ? j.deg.map((v) => fix(v, 2)).join('|') : '', z: jOk && Array.isArray(j.zone) ? j.zone.join('|') : '',
             p: pOk ? [...p.pos_mm.map((v) => fix(v, 1)), ...p.rpy_deg.map((v) => fix(v, 1))].join('|') : '' };
  });
  const none = t('page.teach.ro_none');
  const zone = r.z ? r.z.split('|') : [];
  const pose = r.p ? r.p.split('|') : null;
  return html`<div class="pg-teach-ro" role="status">
    <div class="pg-teach-ro__j">
      <span class="pg-teach-ro__k">${t('page.teach.ro_j')}</span>
      ${r.j ? r.j.split('|').map((v, i) => html`<span key=${i} class=${`pg-teach-ro__v pg-teach-ro__v--z${zone[i] || 0}`}>${v}</span>`)
            : html`<span class="pg-teach-ro__v">${none}</span>`}
    </div>
    <div class="pg-teach-ro__p">${pose
      ? t('page.teach.ro_pose', { x: pose[0], y: pose[1], z: pose[2], rx: pose[3], ry: pose[4], rz: pose[5] })
      : t('page.teach.ro_pose_none', { none })}</div>
  </div>`;
}

/** The other pages of the TEACH group (JOG, PROGRAM) as keys at the foot of the tools, in place of the shell's
 *  sub-tab row in the wide layouts (ctx.nav of shell/app.js: the same pages, the same tab switch). */
function GroupKeys({ ctx }) {
  ctx.useStore((s) => s.conn.role);   // the pages offered follow the role
  const nav = ctx.nav;
  if (!nav || !nav.inline) return null;
  const others = nav.group.filter((p) => p.id !== nav.current);
  if (!others.length) return null;
  return html`<div class="pg-teach-two pg-teach-group">
    ${others.map((p) => html`<button type="button" class="ui-btn pg-teach-group__key" key=${p.id}
                                     onClick=${() => nav.go(p.id)}>${ctx.t('page.teach.open_page', { page: ctx.t(p.title) })}</button>`)}
  </div>`;
}

function TeachPage({ ctx }) {
  const e = useProgramEditor(ctx);
  const { Button, Table, NumberField, t, name, dirty, warnings, showWarnings, can, openFlow, saveFlow, tbox,
          onClickCapture, columns, steps, sel, onSelect, editFlow, running, live, addFlow, recordFlow, recSpeed, speedRange,
          some, duplicateFlow, deleteFlow, runToFlow, atTop, atBottom, moveFlow, status, statusKind, doc } = e;
  const side = ctx.useStore((s) => (s.ui.jogSide === 'left' ? 'left' : 'right'));
  const mode = ctx.useStore(modeOf);
  const view = ctx.useStore((s) => (VIEWS.includes(s.ui.teach_view) ? s.ui.teach_view : 'list'));
  const jogOk = ctx.useStore(canJog);
  const setView = (v) => ctx.store.setIn('ui', { teach_view: v });
  const recL = !can.record || !can.joints || !can.pose || !doc;
  const recJ = !can.record || !can.joints || !doc;

  // the draft's header (NO. / TYPE / ... / SPD); the cells are the program page's own
  const cols = columns.map((c) => (c.key === 'n'
    // draft: "001", "002" ... left-aligned mono
    ? { ...c, label: t('page.teach.col.n'), align: 'left', render: (_r, i) => String(i + 1).padStart(3, '0') }
    : { ...c, label: t(`page.teach.col.${c.key}`) }));
  // "the new step goes here" (draft .ins): the row a TEACH / Add lands after - the same rule as the
  // editor's insertIndex (after the last selected row, else at the end)
  const insertAfter = steps.length ? steps[sel.length ? sel[sel.length - 1] : steps.length - 1] : null;
  const rowClass = (r) => [r.type === 'COMMENT' ? 'pg-program-row--comment' : r.type === 'LABEL' ? 'pg-program-row--label' : '',
                           r === insertAfter ? 'ui-row--insert' : ''].filter(Boolean).join(' ');

  const table = html`<div class="pg-teach-table pg-program-table" ref=${tbox.ref} onClickCapture=${onClickCapture}>
    <${Table} columns=${cols} rows=${steps} rowKey=${(_r, i) => i} selected=${sel} onSelect=${onSelect}
        onActivate=${(row) => { const i = steps.indexOf(row); if (i >= 0) editFlow(i); }}
        activeKey=${running && live.index >= 0 ? live.index : null}
        rowClass=${rowClass} />
  </div>`;

  return html`<div class=${`pg-teach-root pg-teach-root--${side}`} data-side=${side}>
    <div class="pg-teach-left">
      <div class="pg-teach-prog">
        <div class="pg-teach-file">
          <button type="button" class="ui-btn pg-teach-name" title=${t('page.program.open_tip')} disabled=${!can.list || !can.open}
                  onClick=${openFlow}>${t('page.teach.program', { name: name || t('page.program.unsaved') })}</button>
          <span class=${`pg-teach-dirty${dirty ? ' pg-teach-dirty--on' : ''}`}>${dirty ? t('page.teach.dirty') : t('page.teach.clean')}</span>
          <span class="pg-teach-count">${t('page.teach.steps_n', { n: steps.length })}</span>
          ${warnings.length ? html`<${Button} label=${t('page.program.warnings_btn', { n: warnings.length })} onClick=${showWarnings} />` : null}
          <div class="pg-teach-3d" title=${t('page.teach.view_tip')}>
            <span class="pg-teach-3d__k">${t('page.teach.view_label')}</span>
            <${Segmented} cls="pg-teach-3d__seg" value=${view} onChange=${setView}
                          options=${VIEWS.map((v) => ({ value: v, label: t(`page.teach.view.${v}`) }))} />
          </div>
          <${Button} label=${t('page.teach.new_open')} title=${t('page.program.open_tip')} disabled=${!can.list || !can.open} onClick=${openFlow} />
          <${Button} label=${t('page.teach.save')} kind=${dirty ? 'primary' : ''} disabled=${!can.save} onClick=${() => saveFlow(false)} />
          <${Button} label=${t('page.teach.save_as')} title=${t('page.program.save_as_tip')} disabled=${!can.save} onClick=${() => saveFlow(true)} />
        </div>
        <div class=${`pg-teach-body pg-teach-body--${view}`}>
          ${view !== 'full' ? table : null}
          ${view !== 'list' ? html`<${ctx.ui.ViewSlot} className="pg-teach-view" />` : null}
        </div>
      </div>
      ${status || !jogOk ? html`<div class="pg-teach-foot">
        ${status ? html`<div class=${`pg-program-status${statusKind ? ` pg-program-status--${statusKind}` : ''}`} title=${status}>${status}</div>` : null}
        ${jogOk ? null : html`<${Why} ctx=${ctx} cmd="jog.joint.start" ok=${canJog} cls="pg-jog-why" />`}
      </div>` : null}
      <${ReadOut} ctx=${ctx} />
    </div>
    <div class="pg-teach-tools">
      <${SpeedRow} ctx=${ctx} mode=${mode} />
      <button type="button" class="ui-btn ui-btn--primary pg-teach-teach" disabled=${recL} title=${t('page.teach.teach_tip')}
              onClick=${() => recordFlow('MOVEL')}>
        <span class="pg-teach-teach__big">${t('page.teach.teach')}</span><span class="pg-teach-teach__small">${t('page.teach.teach_sub')}</span>
      </button>
      <div class="pg-teach-two">
        <${Button} label=${t('page.teach.teach_j')} title=${t('page.program.rec_j_tip')} disabled=${recJ} onClick=${() => recordFlow('MOVEJ')} />
        <${Button} label=${t('page.teach.add')} title=${t('page.program.add_tip')} disabled=${!can.add || !doc} onClick=${addFlow} />
        <${Button} label=${can.update ? t('page.teach.edit') : t('page.teach.view_step')} title=${t('page.program.edit_tip')}
                   disabled=${!some} onClick=${() => editFlow()} />
        <${Button} label=${t('page.teach.dup')} title=${t('page.program.dup_tip')} disabled=${!can.dup || !some} onClick=${duplicateFlow} />
        <${Button} label=${t('page.teach.up')} title=${t('page.program.up_tip')} disabled=${!can.move || !some || atTop} onClick=${() => moveFlow(-1)} />
        <${Button} label=${t('page.teach.down')} title=${t('page.program.down_tip')} disabled=${!can.move || !some || atBottom}
                   onClick=${() => moveFlow(1)} />
        <${Button} label=${t('page.teach.goto')} title=${t('page.program.run_to_tip')} disabled=${!can.runTo || sel.length !== 1}
                   onClick=${runToFlow} />
        <${Button} label=${t('page.teach.del')} kind="danger" title=${t('page.program.del_tip')} disabled=${!can.del || !some}
                   onClick=${deleteFlow} />
      </div>
      <div class="pg-teach-recspeed" title=${t('page.program.rec_speed_tip')}>
        <${NumberField} label=${t('page.program.rec_speed')} value=${recSpeed} min=${speedRange[0]} max=${speedRange[1]} decimals=${0}
            unit=${t('page.program.unit_pct')} step=${5} onChange=${(v) => ctx.store.setIn('ui', { program_rec_speed: Math.round(v) })} />
      </div>
      <${GroupKeys} ctx=${ctx} />
    </div>
    <${JogColumn} ctx=${ctx} mode=${mode} />
  </div>`;
}

export default {
  id: 'teach',
  title: 'page.teach.title',
  order: 15,
  minRole: 'viewer',
  dock: 'panel',
  monitor: false,
  component: TeachPage,
};
