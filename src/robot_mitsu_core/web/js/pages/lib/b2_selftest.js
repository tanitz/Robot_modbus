// pages/lib/b2_selftest.js - OWNER: UI implementer B2.
// Regression tests of B2's pages (program, points). NOT imported by any page:
// it runs only when somebody asks for it, in MOCK mode (it refuses to run
// against a real core - it edits the open program and moves the simulated
// robot), in the browser console or from a WebDriver script:
//
//     (await import('/js/pages/lib/b2_selftest.js')).default().then(console.table)
//
// -> [[name, ok, detail], ...]. It drives the real page through its DOM and
// watches the commands the page sends. What it pins down:
//   * the step model: only edited keys travel, joint limits, the name rules;
//   * user data (step / point / program names) is never parsed as HTML;
//   * run-to-step: exactly one row, a question that names the step, nothing
//     sent on Cancel, nothing sent when the program changed meanwhile, never
//     queued behind another action, sent once;
//   * step delete: refused as stale when the program changed while the
//     question was open (never applied to rows the user was not shown);
//   * go-to-point: the question shows the target joints, nothing is sent on
//     Cancel or when the point was re-taught meanwhile;
//   * a long point name does not push the table sideways;
//   * vars: the metadata helpers, the tile grid (D0-D7 | D8-D15), the detail
//     (counter progress, pallet position, steps using the variable), every
//     control sends what it says and is enabled exactly by canSend, the
//     metadata is refetched after a change and after a reconnect, and the
//     page fits its box without a scroll bar at the size it runs in.
import { changedFields, newStepPayload, checkStep, keypadJointLimits, workingCopy, EDIT_KEYS, STEP_TYPES } from './b2_step_model.js';
import { programNameProblem, pointNameProblem, userNameProblem, passwordProblem } from './b2_common.js';
import { metaOf, runVarIndex, varNameCheck } from './vars_meta.js';

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const txt = (el) => (el ? el.textContent.replace(/\s+/g, ' ').trim() : '');

export default async function runB2Selftest() {
  const rmc = window.rmc;
  const mock = window.rmcMock;
  const results = [];
  const check = (name, ok, detail) => { results.push([name, !!ok, ok ? '' : (typeof detail === 'string' ? detail : JSON.stringify(detail))]); return !!ok; };
  if (!rmc || !mock || !rmc.store.get().conn.mock) { check('mock mode', false, 'b2_selftest runs in mock mode only (?mock=1)'); return results; }
  const { store, api } = rmc;
  const ctx0 = rmc.ctx;

  const waitFor = async (fn, ms = 5000, what = '') => {
    const t0 = Date.now();
    for (;;) {
      let v = null;
      try { v = fn(); } catch (e) { v = null; }
      if (v) return v;
      if (Date.now() - t0 > ms) throw new Error(`timed out waiting for ${what || fn}`);
      await sleep(20);
    }
  };
  const visible = (el) => { const r = el.getBoundingClientRect(); return r.width > 0 && r.height > 0; };
  const btn = (scope, label) => {
    const b = [...scope.querySelectorAll('button')].filter(visible).find((x) => txt(x) === label);
    if (!b) throw new Error(`no button "${label}"`);
    return b;
  };
  const dialogs = () => [...document.querySelectorAll('.ui-dialog')];
  const top = () => { const d = dialogs().filter((x) => !x.classList.contains('ui-dialog--under')); return d.length ? d[d.length - 1] : null; };
  const question = (what) => waitFor(top, 5000, what || 'a dialog');
  const answer = async (label) => { const d = top(); btn(d, label).click(); await waitFor(() => !document.contains(d), 5000, 'the dialog to close'); await sleep(50); };
  const toasts = () => [...document.querySelectorAll('.ui-toast')].map(txt);
  const page = async (id) => {
    if (!(id === 'program' && store.get().ui.layout === 'three')) store.setIn('ui', { tab: id });
    return waitFor(() => document.querySelector(`.pg-${id}-root`), 5000, `page ${id}`);
  };
  const idle = () => waitFor(() => store.get().state.core.state === 'IDLE', 60000, 'IDLE');
  const shown = () => waitFor(() => store.get().program && store.get().program.rev === store.get().state.program.rev, 5000, 'the program cache');
  /** Another client edits the open program; resolves when this client's cache shows it. */
  const remoteEdit = async () => {
    const before = store.get().program.rev;
    mock.remoteEdit();
    await waitFor(() => store.get().program.rev !== before, 5000, 'the remote edit');
    await sleep(100);
  };
  const add = async (step) => { const g = await api.command('program.get', {}); await api.command('program.step.add', { rev: g.rev, step }); };

  // every command the pages send while the test runs
  const sent = [];
  const original = api.command;
  api.command = (cmd, args, opts) => {
    const entry = { cmd, args: JSON.parse(JSON.stringify(args || {})), error: '' };
    sent.push(entry);
    return original.call(api, cmd, args, opts).catch((e) => { entry.error = (e && e.code) || 'error'; throw e; });
  };
  const READS = ['program.get', 'points.list', 'path.get', 'programs.list', 'programs.read', 'calib.get', 'hello', 'ping', 'jog.keepalive', 'vars.meta.list'];
  const since = (mark) => sent.slice(mark).filter((e) => !READS.includes(e.cmd));

  try {
    // ---- the step model ---------------------------------------------------------
    const t = (key, params) => `${key} ${JSON.stringify(params || {})}`;
    const row = { ...workingCopy({ type: 'MOVEJ', name: 'P1', joints_deg: [1, 2, 3, 4, 5, 6], speed_pct: 40 }), summary: 's', extra: { blend: 0.5 }, future_key: 7 };
    const edited = { ...workingCopy(row), speed_pct: 55 };
    check('model: an edit sends only the changed key', JSON.stringify(changedFields(row, edited)) === '{"speed_pct":55}', changedFields(row, edited));
    check('model: unknown / read-only keys never travel', STEP_TYPES.every((type) => {
      const p = newStepPayload({ ...workingCopy({ type, name: 'n' }), summary: 's', extra: { a: 1 }, future_key: 1 });
      return Object.keys(p).every((k) => k === 'type' || EDIT_KEYS[type].includes(k));
    }));
    const lim = [[-185.0000001, 185.0000001], [-76, 60], [-220, 150], [-360, 360], [-125, 125], [-360, 360]];
    const kp = keypadJointLimits(lim);
    check('model: keypad joint limits lie inside the exact ones', kp.every((l, i) => l[0] >= lim[i][0] && l[1] <= lim[i][1]) && kp[1][1] === 60 && kp[0][1] === 185, kp);
    const env = { t, limitsDeg: lim, labels: [], points: [] };
    check('model: MOVEJ past a joint limit is an error', checkStep(workingCopy({ type: 'MOVEJ', name: 'x', joints_deg: [0, 60.01, 0, 0, 0, 0] }), env).errors.length === 1);
    check('model: HOME past a joint limit is an error', checkStep(workingCopy({ type: 'HOME', name: 'x', joints_deg: [0, 0, 0, 0, -125.5, 0] }), env).errors.length === 1);
    check('model: MOVEJ on the limit is accepted', checkStep(workingCopy({ type: 'MOVEJ', name: 'x', joints_deg: [0, 60, 0, 0, 0, 0] }), env).errors.length === 0);
    check('model: ranges of DELAY / CALL / SET_VAR / BEND', [
      workingCopy({ type: 'DELAY', name: 'x', delay_ms: -1 }), workingCopy({ type: 'DELAY', name: 'x', delay_ms: 1.5 }),
      workingCopy({ type: 'CALL', name: 'x', repeat: 0 }), workingCopy({ type: 'SET_VAR', name: 'x', var_value: 32768 }),
      workingCopy({ type: 'SET_VAR', name: 'x', var_index: 16 }), workingCopy({ type: 'BEND', name: 'x', bend_angle_deg: 361 }),
      workingCopy({ type: 'MOVEJ', name: 'x', speed_pct: 0 }), workingCopy({ type: 'SET_OUT', name: 'x', io_index: 16 }),
    ].every((s) => checkStep(s, env).errors.length > 0));
    check('names: program', programNameProblem('A3') === '' && !!programNameProblem('') && !!programNameProblem('.x') && !!programNameProblem('a/b')
      && !!programNameProblem('a\\b') && !!programNameProblem('a\u0007') && !!programNameProblem('x'.repeat(201)));
    check('names: point', pointNameProblem('P 1') === '' && !!pointNameProblem('  ') && !!pointNameProblem('<last point>') && !!pointNameProblem('a\n'));
    check('names: user / password', userNameProblem('op_1.a-b') === '' && !!userNameProblem('local') && !!userNameProblem('a b') && !!userNameProblem('x'.repeat(33))
      && passwordProblem('12345678') === '' && !!passwordProblem('1234567') && !!passwordProblem('x'.repeat(129)));

    // ---- a document with markup in every name ---------------------------------------
    const X = '<img src=x onerror=window.__b2xss=1><b>B</b>';
    delete window.__b2xss;
    await api.command('control.take', {});
    await idle();
    await api.command('program.new', { discard: true });
    await add({ type: 'COMMENT', name: X });
    await add({ type: 'MOVEJ', name: 'P2', joints_deg: [1, 0, 0, 0, 0, 0], speed_pct: 100 });
    await add({ type: 'JUMP', name: X, target: X });
    await add({ type: 'MOVEJ', name: 'P4', point_ref: X, speed_pct: 100 });
    await add({ type: 'DELAY', name: 'D5', delay_ms: 100 });
    await shown();
    const prog = await page('program');
    await sleep(300);
    const clean = () => !window.__b2xss && !document.querySelector('.shell-main img, .shell-main b, .ui-dialog img, .ui-dialog b, .ui-toast img, .ui-toast b');
    check('XSS: step names are text in the table', clean() && txt(prog).includes('<img src=x'), txt(prog).slice(0, 120));

    // ---- run-to-step ----------------------------------------------------------------
    const runTo = () => btn(prog, '▷ To');
    store.setIn('ui', { selectedRows: [] }); await sleep(150);
    check('run-to: disabled without a selected row', runTo().disabled);
    store.setIn('ui', { selectedRows: [1, 4] }); await sleep(150);
    check('run-to: disabled with two selected rows', runTo().disabled);
    store.setIn('ui', { selectedRows: [1] }); await sleep(150);
    let mark = sent.length;
    runTo().click();
    let d = await question('the run-to question'); await sleep(100);
    check('run-to: asks and names the step', /step 2/.test(txt(d)) && /MOVEJ/.test(txt(d)) && /P2/.test(txt(d)), txt(d));
    check('run-to: nothing is sent before the answer', since(mark).length === 0, since(mark));
    check('run-to: the focus starts on Cancel', txt(document.activeElement) === 'Cancel', txt(document.activeElement));
    await answer('Cancel'); await sleep(150);
    check('run-to: Cancel sends nothing', since(mark).length === 0 && store.get().state.core.state === 'IDLE', since(mark));
    runTo().click(); await question(); await sleep(100);
    await remoteEdit();
    await answer('▷ Run step 2'); await sleep(300);
    check('run-to: not sent when the program changed while the question was open',
          since(mark).length === 0 && toasts().some((x) => /Not started/.test(x)), [since(mark), toasts()]);
    mark = sent.length;
    runTo().click(); runTo().click();
    await question(); await sleep(200);
    check('run-to: a double tap asks once', dialogs().length === 1, dialogs().length);
    await answer('▷ Run step 2'); await sleep(300);
    check('run-to: sent once, with the row that was shown', dialogs().length === 0 && since(mark).length === 1 && since(mark)[0].cmd === 'program.run_to'
          && since(mark)[0].args.index === 1 && !since(mark)[0].error, since(mark));
    await idle(); await sleep(200);
    // never queued behind another action of the page (a motion command must not fire late)
    mock.latencyMs(600);
    store.setIn('ui', { selectedRows: [4] }); await sleep(150);
    mark = sent.length;
    btn(prog, '▲').click(); runTo().click();
    await sleep(2500);
    mock.latencyMs(0);
    check('run-to: ignored while another action is under way', dialogs().length === 0 && !since(mark).some((e) => e.cmd === 'program.run_to'), since(mark));
    await shown();

    // ---- delete: the rows that were shown, or nothing -----------------------------------
    store.setIn('ui', { selectedRows: [0] }); await sleep(150);
    const count = store.get().program.steps.length;
    mark = sent.length;
    btn(prog, 'Delete').click();
    d = await question('the delete question'); await sleep(100);
    check('delete: asks with the row; the name is text', /Delete step 1/.test(txt(d)) && clean(), txt(d));
    await remoteEdit();
    await answer('Delete'); await sleep(500);
    const del = since(mark).filter((e) => e.cmd === 'program.step.delete');
    check('delete: refused as stale when the program changed while the question was open',
          del.length === 1 && del[0].error === 'stale_rev' && store.get().program.steps.length === count, [since(mark), store.get().program.steps.length]);
    await shown();
    mark = sent.length;
    btn(prog, 'Delete').click(); await question(); await answer('Cancel'); await sleep(150);
    check('delete: Cancel sends nothing', since(mark).length === 0, since(mark));

    // ---- record speed (PAR-1): the page's own value, never the jog speed of the action bar ----
    {
      const recBtn = (label) => btn(prog, label);
      const recorded = async (label) => {
        const m = sent.length;
        recBtn(label).click();
        await waitFor(() => since(m).some((e) => e.cmd === 'program.step.record'), 5000, 'program.step.record');
        await sleep(300); await shown();
        return since(m).find((e) => e.cmd === 'program.step.record');
      };
      store.setIn('ui', { speedPct: 5, selectedRows: [] }); await sleep(200);
      const field = prog.querySelector('.pg-program-recspeed');
      const near = () => {
        const a = field.getBoundingClientRect(), b = recBtn('● Mov L').getBoundingClientRect();
        const mmPx = parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--mm')) || 3.78;
        return Math.hypot(Math.max(0, Math.max(a.left, b.left) - Math.min(a.right, b.right)), Math.max(0, Math.max(a.top, b.top) - Math.min(a.bottom, b.bottom))) / mmPx;
      };
      check('record speed: shown beside Rec J / Rec L, 50 % by default', !!field && /50/.test(txt(field)) && near() < 4, [field && txt(field), field && near()]);
      let rec = await recorded('● Mov J');
      let last = store.get().program.steps[store.get().program.steps.length - 1];
      check('record speed: Rec J stamps 50 % although the action bar is at 5 %', rec && !rec.error && rec.args.speed_pct === 50 && last.type === 'MOVEJ' && last.speed_pct === 50, [rec, last]);
      store.setIn('ui', { program_rec_speed: 35 }); await sleep(200);
      check('record speed: the field follows ui.program_rec_speed', /35/.test(txt(field)), txt(field));
      rec = await recorded('● Mov L');
      last = store.get().program.steps[store.get().program.steps.length - 1];
      check('record speed: Rec L stamps the changed record speed', rec && !rec.error && rec.args.speed_pct === 35 && last.type === 'MOVEL' && last.speed_pct === 35, [rec, last]);
      // Add: the editor starts from the record speed
      btn(prog, '＋ Add').click();
      let dd = await question('the kind picker'); await sleep(100);
      const kind = [...dd.querySelectorAll('button')].filter(visible).find((b) => /MOVEJ/.test(txt(b)));
      kind.click(); await sleep(400);
      dd = await question('the step editor'); await sleep(150);
      check('record speed: an added motion step starts with it', /35/.test(txt(dd)), txt(dd).slice(0, 300));
      ctx0.dialog.closeAll(); await sleep(300);
      store.setIn('ui', { speedPct: 30, program_rec_speed: 50 }); await sleep(150);
      // UI-9: the Data cell of a MOVEL with its own target shows position AND orientation, uncut
      await add({ type: 'MOVEL', name: 'L9', pos_mm: [402.3, -19.9, 1057.6], rpy_deg: [0, 0, 37], speed_pct: 30 });
      await shown(); await sleep(300);
      const cell = [...prog.querySelectorAll('.pg-program-cell-data')].find((c) => /402\/-20\/1058/.test(txt(c)));
      check('program table: a MOVEL target is shown short (whole mm / degrees) with its orientation', !!cell && /0\/0\/37/.test(txt(cell)), [...prog.querySelectorAll('.pg-program-cell-data')].map(txt));
      check('program table: that Data cell is not cut (two lines at most)', !!cell && cell.scrollHeight <= cell.clientHeight + 1 && cell.scrollWidth <= cell.clientWidth + 1
        && cell.closest('tr').getBoundingClientRect().height < 11 * (parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--mm')) || 3.78),
        cell && [cell.scrollHeight, cell.clientHeight, cell.scrollWidth, cell.clientWidth, cell.closest('tr').getBoundingClientRect().height]);
    }

    // ---- points: go-to ----------------------------------------------------------------
    const pts = await page('points');
    await sleep(300);
    if (store.get().points.points.some((p) => p.name === X)) await api.command('points.delete', { name: X });
    await api.command('points.teach', { name: X });
    await waitFor(() => [...pts.querySelectorAll('tbody tr')].some((r) => txt(r).includes('<img')), 5000, 'the taught point');
    check('XSS: point names are text in the table', clean());
    [...pts.querySelectorAll('tbody tr')].find((r) => txt(r).includes('<img')).click(); await sleep(200);
    const point = store.get().points.points.find((p) => p.name === X);
    mark = sent.length;
    btn(pts, '▷ Go to').click();
    d = await question('the go-to question'); await sleep(100);
    const j2 = `${point.joints_deg[1] >= 0 ? '+' : ''}${point.joints_deg[1].toFixed(1)}°`;
    check('go-to: asks, shows the target joints and the speed', txt(d).includes(`J2 ${j2}`) && /J6 /.test(txt(d)) && / %/.test(txt(d)) && clean(), txt(d));
    check('go-to: the focus starts on Cancel', txt(document.activeElement) === 'Cancel', txt(document.activeElement));
    await answer('Cancel'); await sleep(150);
    check('go-to: Cancel sends nothing', since(mark).length === 0, since(mark));
    // the point is re-taught somewhere else while the question is open
    await api.command('move.joints', { joints_deg: point.joints_deg.map((v, i) => (i === 0 ? v + 3 : v)), speed_pct: 100 });
    await sleep(300); await idle();
    mark = sent.length;
    btn(pts, '▷ Go to').click(); await question(); await sleep(100);
    await original.call(api, 'points.teach', { name: X, overwrite: true });
    await waitFor(() => store.get().points.points.find((p) => p.name === X).joints_deg[0] !== point.joints_deg[0], 5000, 'the re-taught point');
    await answer('▷ Go to'); await sleep(300);
    check('go-to: not sent when the point changed while the question was open',
          !since(mark).some((e) => e.cmd === 'move.point') && toasts().some((x) => /Not started/.test(x)), [since(mark), toasts()]);
    mark = sent.length;
    btn(pts, '▷ Go to').click(); await question(); await answer('▷ Go to'); await sleep(300);
    check('go-to: sent after the confirmation', since(mark).length === 1 && since(mark)[0].cmd === 'move.point' && since(mark)[0].args.name === X
          && Number.isInteger(since(mark)[0].args.speed_pct) && !since(mark)[0].error, since(mark));
    await idle();

    // ---- a long point name ------------------------------------------------------------
    const LONG = 'W'.repeat(150);
    await api.command('points.teach', { name: LONG, overwrite: true });
    await waitFor(() => [...pts.querySelectorAll('tbody tr')].some((r) => txt(r).startsWith('WWWW')), 5000, 'the long point');
    await sleep(300);
    const frame = pts.querySelector('.ui-table');
    const wide = frame.getBoundingClientRect().width / (parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--mm')) || 3.78) >= 110;
    check('points: a long name does not push the table sideways', !wide || frame.scrollWidth <= frame.clientWidth + 1, [frame.scrollWidth, frame.clientWidth]);

    await original.call(api, 'points.delete', { name: LONG });
    await original.call(api, 'points.delete', { name: X });

    // ---- vars: metadata, tiles, detail, controls --------------------------------------
    await varsTests({ check, waitFor, page, btn, question, answer, sent, since, store, api, mock, original, visible, add, shown, toasts });

    // ---- leave the mock tidy -----------------------------------------------------------
    await original.call(api, 'program.new', { discard: true });
    store.setIn('ui', { selectedRows: [], points_sel: '' });
  } catch (e) {
    check('EXCEPTION', false, `${e && e.stack ? e.stack : e} | dialog: ${txt(top()).slice(0, 200)} | toasts: ${toasts().join(' / ')}`);
  } finally {
    api.command = original;
    try { mock.latencyMs(0); } catch (e) { /* not this mock */ }
  }
  return results;
}

/** The Vars page (vars.js, lib/vars_meta.js). Runs on the engineer of the mock with the control token. */
async function varsTests(h) {
  const { check, waitFor, page, btn, question, answer, sent, since, store, api, mock, original, visible, add, shown, toasts } = h;
  const mm = parseFloat(getComputedStyle(document.documentElement).getPropertyValue('--mm')) || 3.78;
  const metaList = () => original.call(api, 'vars.meta.list', {});
  const seedMeta = (await metaList()).meta;
  const seedVals = store.get().state.vars.slice();

  // the helpers the Run page uses too
  check('vars lib: metaOf fills the defaults', JSON.stringify(metaOf(null, 3)) === '{"name":"","kind":"value","target":0,"show_on_run":false}'
    && metaOf({ rev: 1, meta: [{ name: 'a', kind: 'x' }] }, 0).kind === 'value' && metaOf([{ name: 'b', kind: 'pallet', target: 4 }], 0).target === 4);
  check('vars lib: runVarIndex', runVarIndex(null) === -1 && runVarIndex([{}, { show_on_run: true }]) === 1 && runVarIndex({ meta: seedMeta }) === 0);
  check('vars lib: the name rule', varNameCheck('  Parts made ').name === 'Parts made' && !!varNameCheck('a\u0007').problem
    && !!varNameCheck('x'.repeat(33)).problem && varNameCheck('\u0e01'.repeat(32)).name === '\u0e01'.repeat(32) && varNameCheck('').name === '');

  await original.call(api, 'vars.set', { index: 0, value: 9230 });
  await original.call(api, 'vars.set', { index: 3, value: 3 });
  const root = await page('vars');
  const tiles = () => [...root.querySelectorAll('.pg-vars-tile')];
  const tile = (i) => tiles()[i];
  const det = () => root.querySelector('.pg-vars-detail');
  await waitFor(() => tiles().length === 16 && /Parts made/.test(txt(tile(0))) && /9230/.test(txt(tile(0))), 5000, 'the 16 tiles with names and values');
  const R = (el) => el.getBoundingClientRect();
  const T = tiles();
  check('vars tiles: D0-D7 in the first column, D8-D15 in the second',
        T.slice(1, 8).every((el, i) => R(el).top > R(T[i]).top && Math.abs(R(el).left - R(T[0]).left) < 2)
        && R(T[8]).left > R(T[0]).right && Math.abs(R(T[8]).top - R(T[0]).top) < 2 && txt(T[7]).startsWith('D7') && txt(T[8]).startsWith('D8'),
        T.map((el) => [txt(el).slice(0, 3), Math.round(R(el).left), Math.round(R(el).top)]));
  check('vars tiles: Dn, name, kind line and the value', /^D0/.test(txt(T[0])) && /Parts made/.test(txt(T[0])) && /counter · target 10000/.test(txt(T[0]))
        && /Total cycles/.test(txt(T[1])) && txt(T[1].querySelector('.pg-vars-tile-kind')) === 'value' && /no name/.test(txt(T[2])) && /pallet · 12 places/.test(txt(T[3]))
        && txt(T[0].querySelector('.pg-vars-tile-value')) === '9230', T.slice(0, 4).map(txt));
  check('vars tiles: the show-on-Run variable is marked', T[0].classList.contains('pg-vars-tile--run') && T.filter((el) => el.classList.contains('pg-vars-tile--run')).length === 1);

  // the layout at the size this runs in (ARCHITECTURE 8)
  {
    const problems = [];
    const rr = R(root);
    if (document.documentElement.scrollHeight > innerHeight + 1 || document.documentElement.scrollWidth > innerWidth + 1) problems.push('page-level scroll');
    if (root.scrollWidth > root.clientWidth + 1) problems.push(`root scrolls sideways ${root.scrollWidth}>${root.clientWidth}`);
    if (store.get().ui.layout === 'two' && root.scrollHeight > root.clientHeight + 1) problems.push(`root scrolls: ${(root.scrollHeight / mm).toFixed(1)} > ${(root.clientHeight / mm).toFixed(1)} mm`);
    const bs = [...root.querySelectorAll('button')].filter(visible);
    for (const b of bs) {
      const r = R(b);
      if (r.width / mm < 8.99 || r.height / mm < 8.99) problems.push(`small "${txt(b).slice(0, 14)}" ${(r.width / mm).toFixed(1)}x${(r.height / mm).toFixed(1)}`);
      if (b.scrollWidth > b.clientWidth + 1) problems.push(`clipped "${txt(b).slice(0, 14)}"`);
      if (r.right > rr.right + 1 || r.left < rr.left - 1) problems.push(`outside "${txt(b).slice(0, 14)}"`);
    }
    for (let i = 0; i < bs.length; i += 1) for (let j = i + 1; j < bs.length; j += 1) {
      const a = R(bs[i]), b = R(bs[j]);
      const d = Math.hypot(Math.max(0, Math.max(a.left, b.left) - Math.min(a.right, b.right)), Math.max(0, Math.max(a.top, b.top) - Math.min(a.bottom, b.bottom))) / mm;
      // the tiles are one list control (like table rows): closer, but never touching
      const list = bs[i].classList.contains('pg-vars-tile') && bs[j].classList.contains('pg-vars-tile');
      if (d < (list ? 0.74 : 1.49)) problems.push(`gap ${d.toFixed(2)} mm "${txt(bs[i]).slice(0, 10)}" / "${txt(bs[j]).slice(0, 10)}"`);
    }
    const walker = document.createTreeWalker(root, NodeFilter.SHOW_TEXT);
    while (walker.nextNode()) {
      const el = walker.currentNode.parentElement;
      if (!walker.currentNode.nodeValue.trim() || !visible(el)) continue;
      const fs = parseFloat(getComputedStyle(el).fontSize) / mm;
      if (fs < 2.19) { problems.push(`font ${fs.toFixed(2)} mm in .${el.className}`); break; }
    }
    check(`vars layout ${innerWidth}x${innerHeight}: box ${Math.round(rr.width / mm)}x${Math.round(rr.height / mm)} mm, 9 mm targets, 1.5 mm gaps, no scroll`,
          problems.length === 0, problems.slice(0, 6).join('; '));
  }

  // the detail: counter, pallet, steps that use the variable
  await add({ type: 'SET_VAR', name: 'cnt', var_index: 0, var_op: '+=', var_value: 1 });
  await add({ type: 'LABEL', name: 'again', target: 'again' });
  await add({ type: 'IF', name: 'full', if_src: 'var', var_index: 0, cmp_op: '>=', var_value: 10000, target: 'again' });
  await add({ type: 'IF', name: 'inp', if_src: 'input', io_index: 0, io_state: true, var_index: 0, target: 'again' });
  await shown();
  await waitFor(() => store.get().program.steps.some((x) => x.type === 'IF' && x.name === 'inp'), 5000, 'the added steps in the program cache');
  const steps = store.get().program.steps;
  const rowSet = steps.findIndex((s) => s.type === 'SET_VAR' && s.name === 'cnt') + 1;
  const rowIf = steps.findIndex((s) => s.type === 'IF' && s.name === 'full') + 1;
  const rowInp = steps.findIndex((s) => s.type === 'IF' && s.name === 'inp') + 1;
  tile(0).click();
  await waitFor(() => store.get().ui.vars_sel === 0 && /D0 · PLC D1000 · COUNTER/.test(txt(det())), 3000, 'D0 selected');
  const used = txt(root.querySelector('.pg-vars-used'));
  check('vars detail: counter "9230 of 10000 · 770 to go" with a progress bar', /9230 of 10000 · 770 to go/.test(txt(det()))
        && /92\.3%/.test(root.querySelector('.pg-vars-bar-fill').getAttribute('style') || ''), txt(det()).slice(0, 160));
  check('vars detail: the steps of the open program that use it (SET_VAR, IF on a variable - not IF on an input)',
        used.includes(`${rowSet} SET_VAR`) && used.includes(`${rowIf} IF`) && !used.includes(`${rowInp} IF`),
        [used, rowSet, rowIf, rowInp, store.get().program.steps.filter((x) => x.type === 'SET_VAR' || x.type === 'IF').map((x) => [x.type, x.var_index, x.if_src])]);
  tile(3).click();
  await waitFor(() => /D3 · PLC D1003 · PALLET/.test(txt(det())), 3000, 'D3 selected');
  check('vars detail: pallet "position 3 of 12"', /position 3 of 12/.test(txt(det())) && /Pallet position/.test(txt(det())) && /Not used by the open program/.test(txt(det())), txt(det()).slice(0, 160));
  tile(2).click();
  await waitFor(() => /D2 · PLC D1002 · VALUE/.test(txt(det())), 3000, 'D2 selected');
  check('vars detail: Set target is disabled for a plain value', btn(det(), 'Set target…').disabled && !btn(det(), 'Name…').disabled);

  // ---- every control sends what it says ----
  const typeInto = async (value) => {
    const d = await question('a keypad / keyboard');
    const input = d.querySelector('input.ui-input');
    input.value = String(value);
    input.dispatchEvent(new Event('input', { bubbles: true }));
    await sleep(80);
    await answer('OK');
  };
  const lastSent = (mark, cmd) => since(mark).filter((e) => e.cmd === cmd).slice(-1)[0];
  tile(0).click(); await sleep(150);
  let mark = sent.length;
  btn(det(), '+1').click();
  await waitFor(() => store.get().state.vars[0] === 9231, 3000, 'D0 = 9231');
  btn(det(), '−1').click();
  await waitFor(() => store.get().state.vars[0] === 9230, 3000, 'D0 = 9230');
  check('vars: +1 / −1 send vars.set with the value ± 1', JSON.stringify(since(mark).map((e) => [e.cmd, e.args])) === JSON.stringify([['vars.set', { index: 0, value: 9231 }], ['vars.set', { index: 0, value: 9230 }]]), since(mark));
  mark = sent.length;
  btn(det(), 'Set value…').click();
  await typeInto(1234);
  await waitFor(() => store.get().state.vars[0] === 1234, 3000, 'D0 = 1234');
  check('vars: Set value… opens the keypad and sends vars.set', JSON.stringify(lastSent(mark, 'vars.set').args) === '{"index":0,"value":1234}', since(mark));
  mark = sent.length;
  btn(det(), 'Name…').click();
  await typeInto('  Good parts ');
  await waitFor(() => /Good parts/.test(txt(tile(0))), 3000, 'the new name on the tile');
  check('vars: Name… sends the trimmed name; the tile follows (vars_meta_rev -> refetch)',
        JSON.stringify(lastSent(mark, 'vars.meta.set').args) === '{"index":0,"name":"Good parts"}' && /Good parts/.test(txt(det())), since(mark));
  mark = sent.length;
  btn(det(), 'Name…').click();
  await typeInto('N'.repeat(40));
  await sleep(300);
  check('vars: a name over 32 characters is refused before sending', !since(mark).length && toasts().some((x) => /too long/.test(x)), [since(mark), toasts()]);

  tile(5).click(); await sleep(150);
  mark = sent.length;
  btn(det(), 'Kind: value').click();
  await waitFor(() => /Kind: counter/.test(txt(det())), 3000, 'kind counter');
  btn(det(), 'Set target…').click();
  await typeInto(50);
  await waitFor(() => /counter · target 50/.test(txt(tile(5))), 3000, 'target 50 on the tile');
  check('vars: Kind cycles value → counter, Set target… sends the target',
        JSON.stringify(since(mark).filter((e) => e.cmd === 'vars.meta.set').map((e) => e.args)) === JSON.stringify([{ index: 5, kind: 'counter' }, { index: 5, target: 50 }]), since(mark));
  btn(det(), 'Kind: counter').click();
  await waitFor(() => /Kind: pallet/.test(txt(det())) && /pallet · 50 places/.test(txt(tile(5))), 3000, 'kind pallet');
  mark = sent.length;
  det().querySelector('.pg-vars-run .ui-toggle').click();
  await waitFor(() => tile(5).classList.contains('pg-vars-tile--run'), 3000, 'D5 shown on Run');
  check('vars: Show on Run moves the mark (only one variable has it)',
        JSON.stringify(lastSent(mark, 'vars.meta.set').args) === '{"index":5,"show_on_run":true}' && !tile(0).classList.contains('pg-vars-tile--run')
        && tiles().filter((el) => el.classList.contains('pg-vars-tile--run')).length === 1);
  await original.call(api, 'vars.set', { index: 5, value: 7 });
  await waitFor(() => /\b7\b/.test(txt(root.querySelector('.pg-vars-big'))), 3000, 'D5 = 7');
  mark = sent.length;
  btn(det(), 'Reset to 0').click();
  let d = await question('the reset-one question'); await sleep(100);
  check('vars: Reset to 0 asks first and names the variable', /Set D5 to 0\? It is 7 now/.test(txt(d)) && !!d.querySelector('.ui-btn--danger'), txt(d));
  await answer('Cancel'); await sleep(150);
  check('vars: Cancel sends nothing', since(mark).length === 0, since(mark));
  btn(det(), 'Reset to 0').click(); await question(); await answer('Reset to 0');
  await waitFor(() => store.get().state.vars[5] === 0, 3000, 'D5 = 0');
  check('vars: Reset to 0 sends vars.set 0 after the confirmation', JSON.stringify(since(mark).map((e) => e.args)) === '[{"index":5,"value":0}]', since(mark));
  mark = sent.length;
  btn(root, 'Reset all').click(); d = await question('the reset-all question'); await sleep(100);
  check('vars: Reset all asks first', /D0-D15/.test(txt(d)));
  await answer('Cancel'); await sleep(150);
  check('vars: Reset all Cancel sends nothing', since(mark).length === 0, since(mark));

  // ---- enabled exactly by canSend ----
  const valueBtns = () => ['Set value…', '−1', '+1', 'Reset to 0', 'Reset all'].map((l) => btn(root, l));
  const metaBtns = () => ['Name…', 'Kind: pallet', 'Set target…'].map((l) => btn(root, l)).concat([det().querySelector('.pg-vars-run .ui-toggle')]);
  mock.setCoreState('RUNNING'); await sleep(300);
  check('vars RUNNING: value controls disabled, names / kind / target / Show on Run still enabled (vars.meta.set)',
        valueBtns().every((b) => b.disabled) && metaBtns().every((b) => !b.disabled), [...valueBtns(), ...metaBtns()].map((b) => [txt(b), b.disabled]));
  mock.setCoreState('IDLE'); await sleep(300);
  await original.call(api, 'control.release', {}); await sleep(300);
  check('vars without the control token: every control disabled', [...valueBtns(), ...metaBtns()].every((b) => b.disabled));
  await original.call(api, 'control.take', {}); await sleep(300);
  check('vars with the control token again: enabled', [...valueBtns(), ...metaBtns()].every((b) => !b.disabled));

  // ---- refetch after a reconnect (hello) ----
  mark = sent.length;
  mock.dropConnection();
  await waitFor(() => store.get().conn.status === 'open' && sent.slice(mark).some((e) => e.cmd === 'vars.meta.list'), 8000, 'vars.meta.list after the reconnect');
  check('vars: the metadata is fetched again after a reconnect', true);
  await original.call(api, 'control.take', {}); await sleep(200);

  // ---- leave the mock as it was ----
  for (const i of [0, 5]) {
    const m = seedMeta[i];
    await original.call(api, 'vars.meta.set', { index: i, name: m.name, kind: m.kind, target: m.target, show_on_run: m.show_on_run });
  }
  for (const i of [0, 3, 5]) await original.call(api, 'vars.set', { index: i, value: seedVals[i] });
  check('vars: the metadata is back to the seed', JSON.stringify((await metaList()).meta) === JSON.stringify(seedMeta));
  store.setIn('ui', { vars_sel: 0 });
}
