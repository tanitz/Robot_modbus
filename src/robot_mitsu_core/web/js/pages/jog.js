// pages/jog.js - OWNER: UI implementer B1.
// Manual motion: joint jog (hold-to-run), Cartesian jog World / Tool (tap = one
// step, hold = continuous line), go-to (pose or joints) and bend (pivot orbit).
//
// Layout (docs/WEB.md 6): the six rows of 12 mm buttons take the height of the
// page box. The HELD buttons stand at the outer edge of the page - which is the
// edge of the screen - so that a hand holding the panel reaches them: the +
// column outermost, the - column beside it, the read-outs next to those; mode,
// speed and step controls take the side toward the middle of the screen. The
// device setting "jog side" (ui.jogSide: 'right' | 'left') says which edge. In
// a narrow box the controls move above the grid, the grid keeps its edge, and
// the page scrolls inside itself.
//
// Safety: every hold goes through HoldButton / TapHoldButton, which implement
// the whole deadman (keepalive, release on pointerup / cancel / blur / hidden /
// unmount). This page only says how to start and how to stop. The buttons are
// enabled by canJog (never canMove: the state is JOG while a button is held).
// Go-to and bend are single-shot motions to a target that is KEPT in the store
// (it survives a change of tab), so one press never moves the robot: the page
// first asks, showing the target, the speed and the path, and sends exactly
// what it showed - if the command is still allowed when the answer comes.
// A Cartesian TAP (one step, no button held, no keepalive) is ended with
// jog.stop when the page is hidden, the window loses the focus, the page is
// left or this view is unmounted: nobody may be looking at the robot then.
import { html, useEffect, useMemo, useRef, useState } from '../lib.js';
import { Button, HoldButton, NumberField, Select, TapHoldButton, Toggle, Value } from '../ui/index.js';
import { canJog, canSend, coreState } from '../store.js';
import { DASH, NumEntry, Segmented, Why, clamp, fmt, refusalKey, rotateByRpy, round, speedPct, stateText, useMounted } from './lib/b1_common.js';

const MODES = ['joint', 'cart', 'goto', 'bend'];
const AXES = ['x', 'y', 'z', 'rx', 'ry', 'rz'];
const FALLBACK_LABELS = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'];
const FALLBACK_LIMITS = {
  speed_pct: [1, 100], cart_speed_mms: [1, 250], bend_speed_dps: [0.1, 15], cart_steps_mm: [0.1, 1, 10, 50],
  cart_steps_deg: [0.1, 1, 5], cart_step_max_mm: 50, cart_step_max_deg: 5, cart_rot_dps: [0.05, 15], cart_hold_ms: 280,
};
const POSE_RANGE_MM = 2000;        // go-to fields: +-2 m, as the old GUI
const BEND_OFFSET_MM = 2000;
const JOG_STOP_TIMEOUT_MS = 1000;
const TAP_FORGET_MS = 400;         // a step that never showed up in a state frame is over after this long

const selLimits = (s) => (s.hello ? s.hello.limits : FALLBACK_LIMITS);
const selLabels = (s) => (s.hello ? s.hello.robot.labels : FALLBACK_LABELS);
const selJoints = (s) => (s.state && s.state.joints.valid ? s.state.joints.deg.map((v) => round(v, 2)) : null);
const selPose = (s) => (s.state && s.state.tcp.valid ? [...s.state.tcp.pos_mm, ...s.state.tcp.rpy_deg].map((v) => round(v, 2)) : null);
/** A Cartesian STEP is in flight: it needs no button held, and every start would be refused until it ends. */
const stepInFlight = (s) => !!s.state && s.state.jog.active && s.state.jog.kind === 'cart_step';
/** Jog buttons: usable when a jog may start, and while this connection's own HOLD runs. */
const selCanJog = (s) => canJog(s) && !stepInFlight(s);
/** The edge of the page (= of the screen) the held buttons stand at: a device setting. */
const selSide = (s) => (s.ui.jogSide === 'left' ? 'left' : 'right');

/** One row of the jog pad: the read-out toward the middle, the - and + buttons at the outer edge
 *  ("-" always left of "+"). */
function padRow(side, cell, minus, plus) {
  return side === 'left' ? [minus, plus, cell] : [cell, minus, plus];
}

/** onStop of every hold button: end THAT session. A stop that was not confirmed is reported - the core's
 *  own deadman (300 ms without keepalive) and the PLC watchdog end the jog in that case. */
function makeJogStop(ctx) {
  return async (session) => {
    for (let attempt = 0; attempt < 2; attempt += 1) {
      try {
        await ctx.api.command('jog.stop', { session }, { timeoutMs: JOG_STOP_TIMEOUT_MS });
        return;
      } catch (e) {
        if (e && e.code === 'timeout' && attempt === 0) continue;      // jog.stop is idempotent: ask once more
        ctx.toast.warn(ctx.t('page.jog.stop_unconfirmed', { text: (e && e.text) || String(e) }));
        return;
      }
    }
  };
}

/** The question before a single-shot motion (go-to, bend). -> true when the operator said yes AND `cmd` is
 *  still allowed (the core may have left IDLE, or the control token may be gone, while the question was open).
 *  The focus starts on Cancel (`danger`), so a stray Enter moves nothing. */
async function confirmMotion(ctx, cmd, title, text) {
  const yes = await ctx.dialog.confirm({ title, text, okLabel: title, danger: true });
  if (!yes) return false;
  const s = ctx.store.get();
  if (canSend(s, cmd)) return true;
  ctx.toast.warn(ctx.t(refusalKey(s, cmd) || 'page.b1.why.state', { state: stateText(ctx.t, coreState(s)) }));
  return false;
}

function ModeTabs({ ctx, mode }) {
  return html`<div class="pg-jog-modes">
    <${Segmented} cls="pg-jog-seg pg-jog-seg--modes" value=${mode} onChange=${(id) => ctx.store.setIn('ui', { jog_mode: id })}
                  options=${MODES.map((id) => ({ value: id, label: ctx.t(`page.jog.mode.${id}`) }))} />
  </div>`;
}

/** Two lines: what the jog is doing / how the last one ended, and a joint parked on its limit. */
export function JogStatus({ ctx }) {
  const { t } = ctx;
  const labels = ctx.useStore(selLabels);
  const j = ctx.useStore((s) => (s.state ? {
    active: s.state.jog.active, kind: s.state.jog.kind, joint: s.state.jog.joint, axis: s.state.jog.axis, dir: s.state.jog.dir,
    frame: s.state.jog.frame, phase: s.state.jog.phase, limit: s.state.jog.limit_joint, ok: s.state.jog.last_ok,
    msg: s.state.jog.last_message,
  } : null));
  let line = ' ';
  let bad = false;
  if (j && j.active) {
    const name = j.kind === 'joint' ? labels[j.joint] : AXES.includes(j.axis) ? t(`page.b1.axis.${j.axis}`) : '';
    const what = name ? t(j.dir < 0 ? 'page.jog.minus' : 'page.jog.plus', { name }) : '';
    const phase = j.phase ? t(`page.jog.phase.${j.phase}`) : '';
    line = t(what ? 'page.jog.status.jogging' : 'page.jog.status.jogging_any', { what, phase });
  } else if (j && j.msg) {
    line = j.msg;                       // text of the core, shown as it is
    bad = !j.ok;
  }
  const limit = j && j.limit >= 0 && labels[j.limit] ? t('page.jog.status.limit', { name: labels[j.limit] }) : ' ';
  return html`<div class="pg-jog-status" role="status">
    <p class=${`pg-jog-line${bad ? ' pg-jog-line--error' : ''}`}>${line}</p>
    <p class="pg-jog-line pg-jog-line--warn">${limit}</p>
  </div>`;
}

/** Progress / result of a go-to or bend (state.job). */
function JobStatus({ ctx }) {
  const { t } = ctx;
  const j = ctx.useStore((s) => (s.state ? {
    active: s.state.job.active, phase: s.state.job.phase, text: s.state.job.text, ok: s.state.job.last_ok,
    result: s.state.job.last_result, tip: Number(s.state.job.tip_speed_mms) || 0,
  } : null));
  // The tool speed a manual straight line really ran at (job.tip_speed_mms, FC3):
  // shown while it runs and kept beside its result (the frame resets it to 0).
  const tipRef = useRef(0);
  const wasActive = useRef(false);
  if (j) {
    if (j.active && !wasActive.current) tipRef.current = 0;      // a new job: forget the last one's speed
    if (j.active && j.tip > 0) tipRef.current = j.tip;
    wasActive.current = j.active;
  }
  const tipText = tipRef.current > 0 ? t('page.jog.status.tip_speed', { speed: fmt(tipRef.current, 0) }) : '';
  let line = ' ';
  let bad = false;
  if (j && j.active) {
    line = j.text || t('page.jog.status.moving', { phase: j.phase ? t(`page.jog.jobphase.${j.phase}`) : '' });
    if (tipText && !/mm\/s/.test(line)) line = `${line} · ${tipText}`;
  } else if (j && j.result) { line = tipText ? `${j.result} · ${tipText}` : j.result; bad = !j.ok; }
  return html`<div class="pg-jog-status" role="status"><p class=${`pg-jog-line${bad ? ' pg-jog-line--error' : ''}`}>${line}</p></div>`;
}

/** THE manual speed ui.speedPct (joint jog, go-to, go-to-point): − value + (2026-11-21: it moved from the
 *  action bar to the pages that move by hand - jog and teach). */
const SPEED_STEP = 5;
export function SpeedControl({ ctx }) {
  const speed = ctx.useStore((s) => Number(s.ui.speedPct) || 1);
  const range = ctx.useStore((s) => (s.hello && s.hello.limits && s.hello.limits.speed_pct) || [1, 100]);
  const setSpeed = (v) => ctx.store.setIn('ui', { speedPct: clamp(Math.round(v), range[0], range[1]) });
  const step = (dir) => setSpeed(dir > 0 ? Math.floor(speed / SPEED_STEP) * SPEED_STEP + SPEED_STEP
                                        : Math.ceil(speed / SPEED_STEP) * SPEED_STEP - SPEED_STEP);
  return html`<div class="pg-jog-speed">
    <${Button} label="−" title=${ctx.t('page.jog.speed')} disabled=${speed <= range[0]} onClick=${() => step(-1)} />
    <${NumberField} label=${ctx.t('page.jog.speed')} value=${speed} min=${range[0]} max=${range[1]} decimals=${0}
                    unit=${ctx.t('page.b1.unit.pct')} step=${SPEED_STEP} onChange=${setSpeed} />
    <${Button} label="+" title=${ctx.t('page.jog.speed')} disabled=${speed >= range[1]} onClick=${() => step(1)} />
  </div>`;
}
const SpeedInfo = SpeedControl;

// ---- joint jog -------------------------------------------------------------------
/** The joint pad: six rows [read-out | J− | J+] with the held buttons at the screen edge (also used by the
 *  teach page). */
export function JointPad({ ctx }) {
  const { t } = ctx;
  const labels = ctx.useStore(selLabels);
  const deg = ctx.useStore(selJoints);
  const zone = ctx.useStore((s) => (s.state ? s.state.joints.zone : null));
  const can = ctx.useStore(selCanJog);
  const side = ctx.useStore(selSide);
  const stop = useMemo(() => makeJogStop(ctx), [ctx]);
  const start = (joint, dir) => ctx.cmd('jog.joint.start', { joint, dir, speed_pct: speedPct(ctx) }).then((d) => (d ? d.session : 0));
  return html`
      <div class="pg-jog-grid">
        ${labels.map((name, i) => {
          const z = deg && zone ? zone[i] : 0;
          return padRow(side, html`
            <div class="pg-jog-cell" key=${`c${i}`}>
              <span class="pg-jog-name">${name}</span>
              <span class=${`pg-jog-val pg-jog-val--z${z}`}>${deg ? fmt(deg[i], 2, true) : DASH}<span class="pg-jog-unit">${t('page.b1.unit.deg')}</span></span>
            </div>`, html`
            <${HoldButton} key=${`m${i}`} label=${t('page.jog.minus', { name })} title=${t('page.jog.hold_title')} disabled=${!can}
                           onStart=${() => start(i, -1)} onStop=${stop} />`, html`
            <${HoldButton} key=${`p${i}`} label=${t('page.jog.plus', { name })} title=${t('page.jog.hold_title')} disabled=${!can}
                           onStart=${() => start(i, 1)} onStop=${stop} />`);
        })}
      </div>`;
}

function JointMode({ ctx, mode }) {
  const { t } = ctx;
  return html`
    <div class="pg-jog-side">
      <${ModeTabs} ctx=${ctx} mode=${mode} />
      <${SpeedInfo} ctx=${ctx} />
      <p class="pg-jog-hint">${t('page.jog.joint_hint')}</p>
      <${JogStatus} ctx=${ctx} />
      <${Why} ctx=${ctx} cmd="jog.joint.start" ok=${selCanJog} cls="pg-jog-why" />
      <${ctx.ui.ViewSlot} className="pg-jog-view" />
    </div>
    <div class="pg-jog-main pg-jog-main--pad"><${JointPad} ctx=${ctx} /></div>`;
}

// ---- Cartesian jog ---------------------------------------------------------------
/** The stored step when it is one of the offered ones, else the offered step nearest to 1. */
function pickStep(options, stored) {
  if (options.includes(stored)) return stored;
  return options.includes(1) ? 1 : options[0];
}

/** The Cartesian jog of one view: settings from the store, tap = one step (its session is stopped when
 *  nobody may be looking any more), hold = continuous line. Used by the jog page and the teach page. */
export function useCartJog(ctx) {
  const lim = ctx.useStore(selLimits);
  const u = ctx.useStore((s) => ({ frame: s.ui.cartFrame, stepMm: s.ui.cartStepMm, stepDeg: s.ui.cartStepDeg, speed: s.ui.cartSpeedMms }));
  const stop = useMemo(() => makeJogStop(ctx), [ctx]);
  const frame = u.frame === 'tool' ? 'tool' : 'world';
  const stepMm = pickStep(lim.cart_steps_mm, u.stepMm);
  const stepDeg = pickStep(lim.cart_steps_deg, u.stepDeg);
  const speedRaw = Number(u.speed);
  const speed = clamp(Number.isFinite(speedRaw) ? speedRaw : lim.cart_speed_mms[0], lim.cart_speed_mms[0], lim.cart_speed_mms[1]);
  const rot = Math.max(lim.cart_rot_dps[0], (speed / lim.cart_speed_mms[1]) * lim.cart_rot_dps[1]);
  const args = (axis, dir) => ({ axis, dir, frame, speed_mms: speed });
  // One step per tap, and never a queue of steps: a tap while the previous step command is still unanswered
  // is dropped (a slow link must not turn three impatient taps into three steps that run later).
  const tapPending = useRef(false);
  // The step this page started: its session is remembered from the reply until a state frame shows that it
  // has ended, so that it can be STOPPED when nobody may be looking any more (endTap below). A step needs no
  // button held and no keepalive - up to 50 mm at 1 mm/s it runs for 50 s - and a browser keeps the socket
  // of a hidden tab open, so the core's own "connection closed" stop does not cover this.
  const tapRun = useRef({ session: 0, seen: false, at: 0, stopOnReply: false });
  const tap = (axis, dir) => {
    if (tapPending.current) return;
    const linear = axis.length === 1;
    const step = linear ? Math.min(stepMm, lim.cart_step_max_mm) : Math.min(stepDeg, lim.cart_step_max_deg);
    const r = tapRun.current;
    tapPending.current = true;
    r.stopOnReply = false;
    ctx.cmd('jog.cart.start', { ...args(axis, dir), mode: 'step', step }).then((d) => {
      tapPending.current = false;
      const session = d && typeof d.session === 'number' && d.session > 0 ? d.session : 0;
      if (!session) return;
      if (r.stopOnReply) { r.stopOnReply = false; stop(session); return; }     // hidden / left while the start was on its way
      r.session = session;
      r.seen = false;
      r.at = performance.now();
    });
  };
  useEffect(() => {
    /** End the step this page started (jog.stop names its session: it can never end somebody else's jog). */
    const endTap = () => {
      const r = tapRun.current;
      if (tapPending.current) { r.stopOnReply = true; return; }
      if (!r.session) return;
      const session = r.session;
      r.session = 0;
      stop(session);
    };
    const onVisibility = () => { if (document.hidden) endTap(); };
    const off = ctx.store.subscribe((s) => {
      const r = tapRun.current;
      if (!r.session || !s.state) return;
      const j = s.state.jog;
      if (j.active && j.session === r.session) { r.seen = true; return; }
      if (r.seen || performance.now() - r.at > TAP_FORGET_MS) r.session = 0;     // the step is over: nothing to stop
    });
    window.addEventListener('blur', endTap);
    window.addEventListener('pagehide', endTap);
    document.addEventListener('visibilitychange', onVisibility);
    return () => {
      window.removeEventListener('blur', endTap);
      window.removeEventListener('pagehide', endTap);
      document.removeEventListener('visibilitychange', onVisibility);
      off();
      endTap();                              // another tab / another jog mode: this view is gone
    };
  }, []);
  const hold = (axis, dir) => ctx.cmd('jog.cart.start', { ...args(axis, dir), mode: 'hold' }).then((d) => (d ? d.session : 0));
  return { lim, frame, stepMm, stepDeg, speed, rot, tap, hold, stop };
}

/** The Cartesian pad: six rows [read-out | − | +] (tap = one step, hold = continuous). */
export function CartPad({ ctx, jog }) {
  const { t } = ctx;
  const pose = ctx.useStore(selPose);
  const can = ctx.useStore(selCanJog);
  const side = ctx.useStore(selSide);
  const { lim, tap, hold, stop } = jog;
  return html`
      <div class="pg-jog-grid">
        ${AXES.map((axis, i) => {
          const name = t(`page.b1.axis.${axis}`);
          return padRow(side, html`
            <div class="pg-jog-cell" key=${`c${axis}`}>
              <span class="pg-jog-name">${name}</span>
              <span class="pg-jog-val">${pose ? fmt(pose[i], 2, true) : DASH}<span class="pg-jog-unit">${t(i < 3 ? 'page.b1.unit.mm' : 'page.b1.unit.deg')}</span></span>
            </div>`, html`
            <${TapHoldButton} key=${`m${axis}`} label=${t('page.jog.minus', { name })} title=${t('page.jog.tap_title')} disabled=${!can}
                              holdMs=${lim.cart_hold_ms} onTap=${() => tap(axis, -1)} onHoldStart=${() => hold(axis, -1)} onHoldStop=${stop} />`, html`
            <${TapHoldButton} key=${`p${axis}`} label=${t('page.jog.plus', { name })} title=${t('page.jog.tap_title')} disabled=${!can}
                              holdMs=${lim.cart_hold_ms} onTap=${() => tap(axis, 1)} onHoldStart=${() => hold(axis, 1)} onHoldStop=${stop} />`);
        })}
      </div>`;
}

function CartMode({ ctx, mode }) {
  const { t } = ctx;
  const jog = useCartJog(ctx);
  const { lim, frame, stepMm, stepDeg, speed, rot } = jog;
  return html`
    <div class="pg-jog-side">
      <${ModeTabs} ctx=${ctx} mode=${mode} />
      <div class="pg-jog-field">
        <span class="pg-jog-label">${t('page.jog.frame')}</span>
        <${Segmented} cls="pg-jog-seg" value=${frame} onChange=${(v) => ctx.store.setIn('ui', { cartFrame: v })}
                      options=${[{ value: 'world', label: t('page.jog.frame.world') }, { value: 'tool', label: t('page.jog.frame.tool') }]} />
      </div>
      <div class="pg-jog-field">
        <span class="pg-jog-label">${t('page.jog.step_mm')}</span>
        <${Segmented} cls="pg-jog-seg" value=${stepMm} onChange=${(v) => ctx.store.setIn('ui', { cartStepMm: v })}
                      options=${lim.cart_steps_mm.map((v) => ({ value: v, label: String(v) }))} />
      </div>
      <div class="pg-jog-field">
        <span class="pg-jog-label">${t('page.jog.step_deg')}</span>
        <${Segmented} cls="pg-jog-seg" value=${stepDeg} onChange=${(v) => ctx.store.setIn('ui', { cartStepDeg: v })}
                      options=${lim.cart_steps_deg.map((v) => ({ value: v, label: String(v) }))} />
      </div>
      <div class="pg-jog-field">
        <${NumberField} label=${t('page.jog.cart_speed')} value=${speed} min=${lim.cart_speed_mms[0]} max=${lim.cart_speed_mms[1]}
                        decimals=${0} unit=${t('page.b1.unit.mms')} onChange=${(v) => ctx.store.setIn('ui', { cartSpeedMms: v })} />
        <span class="pg-jog-hint">${t('page.jog.rot_speed', { v: fmt(rot, rot < 1 ? 2 : 1) })}</span>
      </div>
      <p class="pg-jog-hint">${t('page.jog.cart_hint')}</p>
      <${JogStatus} ctx=${ctx} />
      <${Why} ctx=${ctx} cmd="jog.cart.start" ok=${selCanJog} cls="pg-jog-why" />
      <${ctx.ui.ViewSlot} className="pg-jog-view" />
    </div>
    <div class="pg-jog-main pg-jog-main--pad"><${CartPad} ctx=${ctx} jog=${jog} /></div>`;
}

// ---- go-to -----------------------------------------------------------------------
/** A command of a single press: the button is busy until the reply is there (no double start). */
function useBusy() {
  const mounted = useMounted();
  const [busy, setBusy] = useState(false);
  const run = async (fn) => {
    if (busy) return;
    setBusy(true);
    try { await fn(); } finally { if (mounted.current) setBusy(false); }
  };
  return [busy, run];
}

function GotoSide({ ctx, mode, kind, cmd, hasTarget, canMove, busy, onMove, onReset, local, hint, children }) {
  const { t } = ctx;
  return html`<div class="pg-jog-side">
    <${ModeTabs} ctx=${ctx} mode=${mode} />
    <div class="pg-jog-field">
      <span class="pg-jog-label">${t('page.jog.goto.target')}</span>
      <${Segmented} cls="pg-jog-seg" value=${kind} onChange=${(v) => ctx.store.setIn('ui', { jog_goto_kind: v })}
                    options=${[{ value: 'pose', label: t('page.jog.goto.pose') }, { value: 'joints', label: t('page.jog.goto.joints') }]} />
    </div>
    ${children}
    <${SpeedInfo} ctx=${ctx} />
    <div class="pg-jog-actions">
      <${Button} label=${t('page.jog.goto.reset')} disabled=${!hasTarget} onClick=${onReset} />
      <${Button} label=${t(kind === 'pose' ? 'page.jog.goto.move_pose' : 'page.jog.goto.move_joints')} kind="primary"
                 disabled=${!hasTarget || !canMove || busy} onClick=${onMove} />
    </div>
    <${JobStatus} ctx=${ctx} />
    <p class="pg-jog-hint">${hint || ' '}</p>
    ${local ? html`<p class="pg-jog-why" role="status">${local}</p>` : html`<${Why} ctx=${ctx} cmd=${cmd} cls="pg-jog-why" />`}
  </div>`;
}

function GotoPose({ ctx, mode }) {
  const { t } = ctx;
  const live = ctx.useStore(selPose);
  const target = ctx.useStore((s) => s.ui.jog_goto_pose || null);
  const linear = ctx.useStore((s) => !!s.ui.jog_goto_linear);
  const lim = ctx.useStore(selLimits);
  const can = ctx.useStore((s) => canSend(s, 'move.pose'));
  const [busy, run] = useBusy();
  const shown = target || live;
  const setAxis = (i, v) => {
    const base = target || live;
    if (!base) return;
    const next = base.slice();
    next[i] = v;
    ctx.store.setIn('ui', { jog_goto_pose: next });
  };
  const move = () => run(async () => {
    const args = { pos_mm: target.slice(0, 3), rpy_deg: target.slice(3), speed_pct: speedPct(ctx), linear };     // what is shown is what is sent
    const text = t(linear ? 'page.jog.goto.confirm_pose_linear' : 'page.jog.goto.confirm_pose', {
      x: fmt(target[0], 2, true), y: fmt(target[1], 2, true), z: fmt(target[2], 2, true),
      rx: fmt(target[3], 2, true), ry: fmt(target[4], 2, true), rz: fmt(target[5], 2, true), speed: args.speed_pct,
      cap: fmt(lim.cart_speed_mms[1], 0) });
    if (await confirmMotion(ctx, 'move.pose', t('page.jog.goto.move_pose'), text)) await ctx.cmd('move.pose', args);
  });
  const local = !shown ? t('page.jog.no_pose') : '';
  const hint = shown && !target ? t('page.jog.goto.edit_hint') : '';
  return html`
    <${GotoSide} ctx=${ctx} mode=${mode} kind="pose" cmd="move.pose" hasTarget=${!!target} canMove=${can} busy=${busy} onMove=${move}
                 onReset=${() => ctx.store.setIn('ui', { jog_goto_pose: null })} local=${local} hint=${hint}>
      <div class="pg-jog-field">
        <${Toggle} label=${t('page.jog.goto.linear')} value=${linear} onChange=${(v) => ctx.store.setIn('ui', { jog_goto_linear: v })} />
      </div>
    <//>
    <div class="pg-jog-main">
      <div class="pg-jog-form">
        <span class="pg-jog-head"></span><span class="pg-jog-head">${t('page.jog.goto.col_target')}</span><span class="pg-jog-head">${t('page.jog.goto.col_live')}</span>
        ${AXES.map((axis, i) => {
          const linearAxis = i < 3;
          const unit = t(linearAxis ? 'page.b1.unit.mm' : 'page.b1.unit.deg');
          const name = t(`page.b1.axis.${axis}`);
          const set = !!target && !!live && Math.abs(target[i] - live[i]) > 0.005;
          return html`
            <span class="pg-jog-name" key=${`n${axis}`}>${name}</span>
            <div class=${`pg-jog-entry${set || (target && !live) ? ' pg-jog-entry--set' : ''}`} key=${`e${axis}`}>
              <${NumEntry} ctx=${ctx} title=${t('page.jog.goto.field', { name })} value=${shown ? shown[i] : null} disabled=${!shown}
                           min=${linearAxis ? -POSE_RANGE_MM : -180} max=${linearAxis ? POSE_RANGE_MM : 180} decimals=${2} unit=${unit} sign=${true}
                           onChange=${(v) => setAxis(i, v)} />
            </div>
            <span class="pg-jog-val" key=${`l${axis}`}>${live ? fmt(live[i], 2, true) : DASH}<span class="pg-jog-unit">${unit}</span></span>`;
        })}
      </div>
    </div>`;
}

function GotoJoints({ ctx, mode }) {
  const { t } = ctx;
  const labels = ctx.useStore(selLabels);
  const limits = ctx.useStore((s) => (s.hello ? s.hello.robot.limits_deg : null));
  const live = ctx.useStore(selJoints);
  const target = ctx.useStore((s) => s.ui.jog_goto_joints || null);
  const can = ctx.useStore((s) => canSend(s, 'move.joints'));
  const [busy, run] = useBusy();
  const shown = target || live;
  // Preview of the target in the 3D view (a third colour; the shell never touches it).
  useEffect(() => {
    let timer = null;
    let gone = false;
    const apply = () => {
      if (gone) return;
      const v = ctx.viewer.current;
      if (v) { v.setPreview(target); return; }
      if (target) timer = setTimeout(apply, 500);          // the 3D view is loaded lazily: try again
    };
    apply();
    return () => { gone = true; clearTimeout(timer); };
  }, [target]);
  useEffect(() => () => { const v = ctx.viewer.current; if (v) v.setPreview(null); }, []);
  const setJoint = (i, v) => {
    const base = target || live;
    if (!base) return;
    const next = base.slice();
    next[i] = v;
    ctx.store.setIn('ui', { jog_goto_joints: next });
  };
  const move = () => run(async () => {
    const args = { joints_deg: target.slice(), speed_pct: speedPct(ctx) };                                        // what is shown is what is sent
    const list = labels.map((name, i) => t('page.jog.goto.confirm_joint', { name, value: fmt(target[i], 2, true) })).join(t('page.b1.list_sep'));
    if (await confirmMotion(ctx, 'move.joints', t('page.jog.goto.move_joints'), t('page.jog.goto.confirm_joints', { list, speed: args.speed_pct }))) {
      await ctx.cmd('move.joints', args);
    }
  });
  const local = !shown ? t('page.jog.no_joints') : '';
  const hint = shown && !target ? t('page.jog.goto.edit_hint') : '';
  return html`
    <${GotoSide} ctx=${ctx} mode=${mode} kind="joints" cmd="move.joints" hasTarget=${!!target} canMove=${can} busy=${busy} onMove=${move}
                 onReset=${() => ctx.store.setIn('ui', { jog_goto_joints: null })} local=${local} hint=${hint}>
      <div class="pg-jog-field">
        <${Button} label=${t('page.jog.goto.home')} onClick=${() => ctx.store.setIn('ui', { jog_goto_joints: [0, 0, 0, 0, 0, 0] })} />
        <span class="pg-jog-hint">${t('page.jog.goto.preview_hint')}</span>
      </div>
    <//>
    <div class="pg-jog-main">
      <div class="pg-jog-form">
        <span class="pg-jog-head"></span><span class="pg-jog-head">${t('page.jog.goto.col_target')}</span><span class="pg-jog-head">${t('page.jog.goto.col_live')}</span>
        ${labels.map((name, i) => {
          const unit = t('page.b1.unit.deg');
          const lo = limits ? Math.ceil(limits[i][0] * 100) / 100 : -360;
          const hi = limits ? Math.floor(limits[i][1] * 100) / 100 : 360;
          const set = !!target && !!live && Math.abs(target[i] - live[i]) > 0.005;
          return html`
            <span class="pg-jog-name" key=${`n${i}`}>${name}</span>
            <div class=${`pg-jog-entry${set || (target && !live) ? ' pg-jog-entry--set' : ''}`} key=${`e${i}`}>
              <${NumEntry} ctx=${ctx} title=${t('page.jog.goto.field', { name })} value=${shown ? shown[i] : null} disabled=${!shown}
                           min=${lo} max=${hi} decimals=${2} unit=${unit} sign=${true} onChange=${(v) => setJoint(i, v)} />
            </div>
            <span class="pg-jog-val" key=${`l${i}`}>${live ? fmt(live[i], 2, true) : DASH}<span class="pg-jog-unit">${unit}</span></span>`;
        })}
      </div>
    </div>`;
}

function GotoMode({ ctx, mode }) {
  const kind = ctx.useStore((s) => (s.ui.jog_goto_kind === 'joints' ? 'joints' : 'pose'));
  return kind === 'joints' ? html`<${GotoJoints} ctx=${ctx} mode=${mode} />` : html`<${GotoPose} ctx=${ctx} mode=${mode} />`;
}

// ---- bend ------------------------------------------------------------------------
const BEND_DEFAULT = { src: '', off: [0, 0, 0], angle: 0, speed: null };

function BendMode({ ctx, mode }) {
  const { t } = ctx;
  const lim = ctx.useStore(selLimits);
  const defSpeed = ctx.useStore((s) => (s.hello ? s.hello.defaults.bend_speed_dps : 5));
  const stored = ctx.useStore((s) => s.ui.jog_bend || null);
  const dies = ctx.useStore((s) => s.points.points.filter((p) => p.kind === 'die'));
  const pose = ctx.useStore(selPose);
  const can = ctx.useStore((s) => canSend(s, 'move.bend'));
  const [busy, run] = useBusy();
  const b = stored || BEND_DEFAULT;
  const speed = clamp(b.speed === null ? defSpeed : b.speed, lim.bend_speed_dps[0], lim.bend_speed_dps[1]);
  const set = (patch) => ctx.store.setIn('ui', { jog_bend: { ...b, ...patch } });
  const point = b.src ? dies.find((p) => p.name === b.src) || null : null;
  const byOffset = !b.src;

  // Live read-out, as the old bend panel: P = the pivot (die line) in world, radius = the swing radius about World-Y.
  let pivot = null;
  if (point) pivot = point.pos_mm;
  else if (byOffset && pose) {
    const ow = rotateByRpy(pose.slice(3), b.off);
    pivot = [pose[0] + ow[0], pose[1] + ow[1], pose[2] + ow[2]];
  }
  const radius = pivot && pose ? Math.hypot(pose[0] - pivot[0], pose[2] - pivot[2]) : null;

  const local = b.src && !point ? t('page.jog.bend.point_missing', { name: b.src })
    : byOffset && !pose ? t('page.jog.no_pose')
    : b.angle === 0 ? t('page.jog.bend.need_angle') : '';
  const bend = () => run(async () => {
    const args = point ? { angle_deg: b.angle, speed_dps: speed, point: point.name }                              // what is shown is what is sent
      : { angle_deg: b.angle, speed_dps: speed, offset_mm: b.off.slice() };
    const text = t(point ? 'page.jog.bend.confirm_point' : 'page.jog.bend.confirm_offset', {
      angle: fmt(b.angle, 1, true), speed: fmt(speed, 1), name: point ? point.name : '',
      x: pivot ? fmt(pivot[0], 1, true) : DASH, y: pivot ? fmt(pivot[1], 1, true) : DASH, z: pivot ? fmt(pivot[2], 1, true) : DASH,
      radius: radius === null ? DASH : fmt(radius, 0) });
    if (await confirmMotion(ctx, 'move.bend', t('page.jog.bend.go'), text)) await ctx.cmd('move.bend', args);
  });
  const options = [{ value: '', label: t('page.jog.bend.src_offset') }, ...dies.map((p) => ({ value: p.name, label: p.name }))];
  if (b.src && !point) options.push({ value: b.src, label: t('page.jog.bend.src_missing', { name: b.src }) });
  const mmUnit = t('page.b1.unit.mm');
  return html`
    <div class="pg-jog-side">
      <${ModeTabs} ctx=${ctx} mode=${mode} />
      <div class="pg-jog-readout">
        <span class="pg-jog-label">${t('page.jog.bend.pivot_p')}</span>
        <span class="pg-jog-val">${pivot ? t('page.jog.bend.pivot_value', { x: fmt(pivot[0], 1, true), y: fmt(pivot[1], 1, true), z: fmt(pivot[2], 1, true) }) : t('page.jog.bend.waiting')}</span>
        <span class="pg-jog-label">${t('page.jog.bend.radius')}</span>
        <span class="pg-jog-val">${radius === null ? DASH : fmt(radius, 0)}<span class="pg-jog-unit">${mmUnit}</span></span>
      </div>
      <p class="pg-jog-hint">${t('page.jog.bend.hint')}</p>
      <div class="pg-jog-actions">
        <${Button} label=${t('page.jog.bend.go')} kind="primary" disabled=${!can || busy || !!local} onClick=${bend} />
      </div>
      <${JobStatus} ctx=${ctx} />
      ${local ? html`<p class="pg-jog-why" role="status">${local}</p>` : html`<${Why} ctx=${ctx} cmd="move.bend" cls="pg-jog-why" />`}
    </div>
    <div class="pg-jog-main">
      <div class="pg-jog-form pg-jog-form--two">
        <div class="pg-jog-wide">
          <${Select} label=${t('page.jog.bend.pivot')} value=${b.src} options=${options} onChange=${(v) => set({ src: v })} />
        </div>
        ${['x', 'y', 'z'].map((axis, i) => html`
          <span class="pg-jog-name" key=${`n${axis}`}>${t('page.jog.bend.offset', { axis: t(`page.b1.axis.${axis}`) })}</span>
          <div class="pg-jog-entry" key=${`e${axis}`}>
            <${NumEntry} ctx=${ctx} title=${t('page.jog.bend.offset_title', { axis: t(`page.b1.axis.${axis}`) })} value=${b.off[i]} disabled=${!byOffset}
                         min=${-BEND_OFFSET_MM} max=${BEND_OFFSET_MM} decimals=${1} unit=${mmUnit} sign=${true}
                         onChange=${(v) => { const off = b.off.slice(); off[i] = v; set({ off }); }} />
          </div>`)}
        <span class="pg-jog-name">${t('page.jog.bend.angle')}</span>
        <div class="pg-jog-entry">
          <${NumEntry} ctx=${ctx} title=${t('page.jog.bend.angle_title')} value=${b.angle} min=${-180} max=${180} decimals=${1}
                       unit=${t('page.b1.unit.deg')} sign=${true} onChange=${(v) => set({ angle: v })} />
        </div>
        <span class="pg-jog-name">${t('page.jog.bend.speed')}</span>
        <div class="pg-jog-entry">
          <${NumEntry} ctx=${ctx} title=${t('page.jog.bend.speed')} value=${speed} min=${lim.bend_speed_dps[0]} max=${lim.bend_speed_dps[1]}
                       decimals=${1} unit=${t('page.b1.unit.dps')} onChange=${(v) => set({ speed: v })} />
        </div>
      </div>
    </div>`;
}

function JogPage({ ctx }) {
  const stored = ctx.useStore((s) => s.ui.jog_mode);
  const mode = MODES.includes(stored) ? stored : 'joint';
  const side = ctx.useStore(selSide);
  const Mode = mode === 'cart' ? CartMode : mode === 'goto' ? GotoMode : mode === 'bend' ? BendMode : JointMode;
  return html`<div class=${`pg-jog-root pg-jog-root--${side} ui-scroll`} data-side=${side}><${Mode} ctx=${ctx} mode=${mode} /></div>`;
}

export default {
  id: 'jog',
  title: 'page.jog.title',
  order: 20,
  minRole: 'viewer',
  dock: 'panel',
  monitor: false,
  component: JogPage,
};
