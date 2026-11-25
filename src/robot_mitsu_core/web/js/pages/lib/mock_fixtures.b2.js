// pages/lib/mock_fixtures.b2.js - OWNER: UI implementer B2 (see mock_fixtures.js).
// Mock-mode seed data for B2's pages (docs/WEB.md 7). The shell's mock (A)
// implements every command B2's pages send, so nothing is re-registered here
// (a handler registered by B would REPLACE A's and drift from its simulated
// robot); this file only adds stored programs to the mock's programs
// directory:
//   AllSteps   every one of the 13 step types, MOVEJ / MOVEL / BEND in each of
//              their editor variants (raw values, bound point, "<last point>",
//              die point, tool-frame offset), IF on an input and on a variable,
//              a CALL of the mock's own "sub" (modelled on programs/*.json,
//              in API units);
//   NewerFile  rows that carry unknown fields of a newer old-GUI version in
//              their read-only `extra` - they must survive every edit.
// Nothing here runs outside mock mode: only the mock backend imports this file.
const LAST_REF = '<last point>';
const applied = new WeakSet();

export default function fixturesB2(mock) {
  if (!mock || typeof mock.patchState !== 'function' || typeof mock.step !== 'function' || applied.has(mock)) return;
  applied.add(mock);
  const S = (partial) => mock.step(partial);
  const programs = {
    AllSteps: [
      S({ type: 'COMMENT', name: 'every step type once' }),
      S({ type: 'HOME', name: 'HOME2', speed_pct: 40 }),
      S({ type: 'SET_VAR', name: 'SET3', var_index: 0, var_op: '=', var_value: 0 }),
      S({ type: 'LABEL', name: 'LBL4', target: 'A' }),
      S({ type: 'MOVEJ', name: 'P005', joints_deg: [-0.78, -41.61, 128.48, 0.71, 90.88, -36.54], speed_pct: 50 }),
      S({ type: 'MOVEJ', name: 'P006', point_ref: 'A3', joints_deg: [12.5, 31.0, 80.2, 0, -91.5, 12.5], speed_pct: 30 }),
      S({ type: 'MOVEL', name: 'L007', joints_deg: [-0.78, -41.61, 128.48, 0.71, 90.88, -36.54],
          pos_mm: [402.3, -19.9, 1057.6], rpy_deg: [179.37, 2.28, 142.64], speed_pct: 50 }),
      S({ type: 'MOVEL', name: 'OP008', point_ref: 'A3', pos_mm: [902.8, -13.2, 1363.0], rpy_deg: [0.4, 0.1, 16.4],
          off_pos_mm: [0, 0, 50], off_frame: 'world', speed_pct: 30 }),
      S({ type: 'MOVEL', name: 'OF009', point_ref: LAST_REF, off_pos_mm: [0, 0, -30], off_rot_deg: [0, 5, 0], off_frame: 'tool',
          speed_pct: 20 }),
      S({ type: 'SET_OUT', name: 'OUT10', io_index: 2, io_state: true }),
      S({ type: 'WAIT_IN', name: 'WAIT11', io_index: 3, io_state: true, timeout_ms: 8000 }),
      S({ type: 'BEND', name: 'B012', point_ref: 'DieCentre', bend_angle_deg: 35, speed_pct: 20 }),
      S({ type: 'BEND', name: 'B013', offset_mm: [0, 0, 152.3], bend_angle_deg: -35, speed_pct: 20 }),
      S({ type: 'DELAY', name: 'D014', delay_ms: 500 }),
      S({ type: 'CALL', name: 'CALL15', target: 'sub', repeat: 2 }),
      S({ type: 'SET_VAR', name: 'SET16', var_index: 0, var_op: '+=', var_value: 1 }),
      S({ type: 'IF', name: 'IF17', if_src: 'var', var_index: 0, cmp_op: '<', var_value: 3, target: 'A' }),
      S({ type: 'IF', name: 'IF18', if_src: 'input', io_index: 5, io_state: false, target: 'END' }),
      S({ type: 'JUMP', name: 'JMP19', target: 'A' }),
      S({ type: 'LABEL', name: 'LBL20', target: 'END' }),
    ],
    NewerFile: [
      S({ type: 'MOVEJ', name: 'P001', joints_deg: [0, 20, 45, 0, -60, 0], speed_pct: 30, extra: { blend: 0.5, zone: 'fine' } }),
      S({ type: 'MOVEL', name: 'L002', joints_deg: [0, 20, 45, 0, -60, 0], pos_mm: [820, 0, 1240], rpy_deg: [0, 0, 0], speed_pct: 20,
          extra: { blend: 0.2 } }),
      S({ type: 'DELAY', name: 'D003', delay_ms: 250 }),
    ],
  };
  mock.patchState((w) => {
    if (!w.programs) return;
    for (const [name, steps] of Object.entries(programs)) {
      if (w.programs[name]) continue;                       // never replace what the mock already has
      w.programs[name] = steps;
      if (w.programMeta) w.programMeta[name] = { mtime: 1763500000 };
    }
  });
}
