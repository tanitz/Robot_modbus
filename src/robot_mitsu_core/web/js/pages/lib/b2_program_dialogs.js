// pages/lib/b2_program_dialogs.js - OWNER: UI implementer B2.
// The in-page dialogs of the program page besides the step editor:
//   AddKindPicker    which step to add (the 13 types; MOVEL in its two flavours)
//   ProgramPicker    Open / New / Delete (the old "Load Program" dialog)
//   SubProgramView   a saved program read with programs.read, its current row
//                    highlighted from state.program.stack while a CALL runs
//   InfoDialog       a list of lines with a Close button (loader warnings)
// Every dialog is rendered by ctx.dialog.open inside the main area and
// resolves with `undefined` when it is dismissed.
import { html, useEffect, useState } from '../../lib.js';
import { canSend } from '../../store.js';
import { send } from './b2_common.js';
import { ADD_KINDS, speedText } from './b2_step_model.js';

/** A step type with the colour class of its group (motion / flow / io / data / note). */
export function typeCell(type) {
  return html`<span class=${`pg-program-type pg-program-type--${String(type).toLowerCase()}`}>${type}</span>`;
}

/** The CALL path of a nested run as text, outermost first, from
 *  state.program.stack: "row 9 > sub: row 2 (pass 1/2)". '' when the run is
 *  not inside a CALL. */
export function callPathText(stack, t) {
  if (!Array.isArray(stack) || stack.length < 2) return '';
  return stack.map((f, i) => (i === 0 ? t('page.program.frame_open', { row: f.index + 1 })
    : t(f.repeat > 1 ? 'page.program.frame_call_n' : 'page.program.frame_call',
        { program: f.program, row: f.index + 1, pass: f.pass, repeat: f.repeat }))).join(t('page.program.frame_sep'));
}

export function InfoDialog({ ctx, title, lines = [], close }) {
  const { Button } = ctx.ui;
  return html`<div class="pg-program-dlg">
    <div class="pg-program-ed-title">${title}</div>
    <div class="pg-program-dlg-lines ui-scroll">
      ${lines.map((l, i) => html`<div class="pg-program-dlg-line" key=${i}>${l}</div>`)}
    </div>
    <div class="pg-program-ed-foot"><${Button} label=${ctx.t('page.program.close')} kind="primary" onClick=${() => close(true)} /></div>
  </div>`;
}

/** -> { kind } (one of ADD_KINDS) or undefined. */
export function AddKindPicker({ ctx, close }) {
  const { Button } = ctx.ui;
  const t = ctx.t;
  return html`<div class="pg-program-dlg">
    <div class="pg-program-ed-title">${t('page.program.add_title')}</div>
    <div class="pg-program-kinds ui-scroll">
      ${ADD_KINDS.map((k) => html`<div class="pg-program-kind" key=${k} data-kind=${k}>
        <${Button} label=${t(`page.program.kind_${k.toLowerCase()}`)} title=${t(`page.program.kind_${k.toLowerCase()}_tip`)}
            onClick=${() => close({ kind: k })} />
      </div>`)}
    </div>
    <div class="pg-program-ed-foot"><${Button} label=${t('page.program.cancel')} onClick=${() => close(undefined)} /></div>
  </div>`;
}

function dateText(mtime) {
  if (typeof mtime !== 'number' || !Number.isFinite(mtime) || mtime <= 0) return '';
  const d = new Date(mtime * 1000);
  const p = (n) => String(n).padStart(2, '0');
  return `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}`;
}

/** The saved programs: pick one to open, start a new one, or delete a file.
 *  -> { action: 'open', name } | { action: 'new' } | undefined.
 *  Deleting happens inside the dialog (with a confirmation), as in the old
 *  GUI; the list follows `programs_changed`. */
export function ProgramPicker({ ctx, current = '', close }) {
  const { Button, Table } = ctx.ui;
  const t = ctx.t;
  const [list, setList] = useState(null);                 // null = loading
  const [failed, setFailed] = useState('');
  const [sel, setSel] = useState(current);
  const can = ctx.useStore((s) => ({ open: canSend(s, 'program.open'), create: canSend(s, 'program.new'),
                                     del: canSend(s, 'programs.delete') }));
  useEffect(() => {
    let gone = false;
    const load = async () => {
      const r = await send(ctx, 'programs.list', {}, { silent: true });
      if (gone) return;
      if (r.ok) { setList(Array.isArray(r.data.programs) ? r.data.programs : []); setFailed(''); }
      else { setList([]); setFailed(r.text); }
    };
    load();
    const off = ctx.api.on('event', (ev) => { if (ev && ev.code === 'programs_changed') load(); });
    return () => { gone = true; off(); };
  }, []);
  const rows = list || [];
  const chosen = rows.some((p) => p.name === sel) ? sel : '';
  const remove = async () => {
    if (!chosen) return;
    const yes = await ctx.dialog.confirm({ title: t('page.program.delete_title'),
                                           text: t('page.program.delete_text', { name: chosen }),
                                           okLabel: t('page.program.delete'), danger: true });
    if (!yes) return;
    const r = await send(ctx, 'programs.delete', { name: chosen });
    if (r.ok) {
      ctx.toast.info(t('page.program.deleted', { name: chosen }));
      setList((old) => (old || []).filter((p) => p.name !== chosen));
      setSel('');
    }
  };
  return html`<div class="pg-program-dlg pg-program-pick">
    <div class="pg-program-ed-title">${t('page.program.open_title')}</div>
    <div class="pg-program-pick-list">
      <${Table} rows=${rows} rowKey="name" selected=${chosen ? [chosen] : []}
          columns=${[
            { key: 'name', label: t('page.program.col_name') },
            { key: 'mtime', label: t('page.program.col_modified'), render: (p) => dateText(p.mtime) },
            { key: 'size', label: t('page.program.col_size'), align: 'right',
              render: (p) => (typeof p.size === 'number' ? t('page.program.size_bytes', { n: p.size }) : '') },
          ]}
          onSelect=${(keys) => setSel(keys.length ? keys[keys.length - 1] : '')}
          onActivate=${(p) => { if (can.open) close({ action: 'open', name: p.name }); }} />
    </div>
    <div class="pg-program-ed-note">${list === null ? t('page.program.loading')
      : failed ? failed : !rows.length ? t('page.program.no_programs') : t('page.program.open_hint')}</div>
    <div class="pg-program-ed-foot">
      <${Button} label=${t('page.program.delete')} kind="danger" disabled=${!can.del || !chosen} onClick=${remove} />
      <${Button} label=${t('page.program.new')} disabled=${!can.create} onClick=${() => close({ action: 'new' })} />
      <${Button} label=${t('page.program.cancel')} onClick=${() => close(undefined)} />
      <${Button} label=${t('page.program.open')} kind="primary" disabled=${!can.open || !chosen}
          onClick=${() => close({ action: 'open', name: chosen })} />
    </div>
  </div>`;
}

/** A saved program, read-only. With `name` it shows that program; without,
 *  it FOLLOWS the run: the program of the deepest CALL frame. The row in
 *  flight is highlighted from state.program.stack (not from the display
 *  label). */
export function SubProgramView({ ctx, name = '', close }) {
  const { Button, Table } = ctx.ui;
  const t = ctx.t;
  const stackJson = ctx.useStore((s) => (s.state ? JSON.stringify(s.state.program.stack || []) : '[]'));
  let stack = [];
  try { stack = JSON.parse(stackJson); } catch (e) { stack = []; }
  const deepest = stack.length > 1 ? stack[stack.length - 1] : null;
  const shown = name || (deepest ? deepest.program : '');
  const [doc, setDoc] = useState(null);                   // { name, steps, warnings } | { error }
  useEffect(() => {
    if (!shown) { setDoc(null); return undefined; }
    let gone = false;
    setDoc(null);
    send(ctx, 'programs.read', { name: shown }, { silent: true }).then((r) => {
      if (!gone) setDoc(r.ok ? r.data : { error: r.text });
    });
    return () => { gone = true; };
  }, [shown]);
  // the frame of the shown program that is deepest in the stack (frame 0 is the OPEN document, not a file)
  let frame = null;
  for (let i = stack.length - 1; i >= 1; i -= 1) { if (stack[i].program === shown) { frame = stack[i]; break; } }
  const steps = doc && Array.isArray(doc.steps) ? doc.steps : [];
  const path = callPathText(stack, t);
  return html`<div class="pg-program-dlg pg-program-sub">
    <div class="pg-program-ed-title">${shown ? t('page.program.sub_title', { name: shown }) : t('page.program.sub_none')}</div>
    ${path ? html`<div class="pg-program-ed-note">${path}</div>` : null}
    <div class="pg-program-pick-list">
      <${Table} rows=${steps} rowKey=${(_r, i) => i} activeKey=${frame ? frame.index : null}
          columns=${[
            { key: 'n', label: t('page.program.col_no'), render: (_r, i) => i + 1 },
            { key: 'type', label: t('page.program.col_type'), render: (r) => typeCell(r.type) },
            { key: 'name', label: t('page.program.col_name') },
            { key: 'summary', label: t('page.program.col_data') },
            { key: 'speed', label: t('page.program.col_speed'), render: (r) => speedText(r) },
          ]} />
    </div>
    ${doc && doc.error ? html`<div class="pg-program-ed-err">${doc.error}</div>` : null}
    ${doc && Array.isArray(doc.warnings) ? doc.warnings.map((x, i) => html`<div class="pg-program-ed-warn" key=${i}>${x}</div>`) : null}
    ${shown && doc === null ? html`<div class="pg-program-ed-note">${t('page.program.loading')}</div>` : null}
    <div class="pg-program-ed-foot"><${Button} label=${t('page.program.close')} kind="primary" onClick=${() => close(true)} /></div>
  </div>`;
}
