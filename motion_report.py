#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
motion_report.py — standalone summary/timeline report for a robot-program
motion log (the CSVs the GUI writes into motion_logs/).

Usage:
    python3 motion_report.py                          # latest motion_*.csv
    python3 motion_report.py motion_logs/motion_20260710_111807.csv
    python3 motion_report.py <csv> --show             # also open a window

Outputs, next to the CSV:
    <name>_report.png   3-panel timeline (position / velocity / tracking lag)
                        with per-step bands
    <name>_report.txt   the same per-step summary table printed to stdout

Log columns used: t_s, step ("idx:name"), jN_des_pos_deg (step target),
jN_cmd_pos_deg (streamed command), jN_act_pos_deg (servo readback).
jN_des_vel/des_acc are ignored (always zero in current logs); velocity is
derived from act_pos instead.
"""

import argparse
import glob
import math
import os
import sys

import numpy as np
import pandas as pd
import matplotlib

NUMJ = 6
JOINTS = [f"j{i}" for i in range(1, NUMJ + 1)]

# validated categorical palette (dataviz reference, light mode), fixed order
SERIES = ["#2a78d6", "#1baf7a", "#eda100", "#008300", "#4a3aa7", "#e34948"]
SURFACE, INK, INK2 = "#fcfcfb", "#0b0b0b", "#52514e"
MUTED, GRID, BASE = "#898781", "#e1e0d9", "#c3c2b7"
DELAY_WASH = "#f0efec"                     # neutral band for non-motion steps

MOVED_DEG = 0.5          # a joint "moved" in a step if act range exceeds this
STEP_KIND = {'L': 'MOVEL', 'J': 'MOVEJ', 'H': 'HOME', 'D': 'DELAY'}


def load(path):
    """Accept both log formats: the old single-page motion_*.csv
    (jN_cmd_pos_deg / jN_act_pos_deg) and the v1.9 two-page *_track.csv
    (jN_target_deg / jN_actual_deg) - normalized to cmd/act names."""
    df = pd.read_csv(path)
    if 'j1_target_deg' in df.columns:
        ren = {f'{j}_target_deg': f'{j}_cmd_pos_deg' for j in JOINTS}
        ren.update({f'{j}_actual_deg': f'{j}_act_pos_deg' for j in JOINTS})
        df = df.rename(columns=ren)
    need = ['t_s', 'step'] + [f"{j}_{c}_pos_deg" for j in JOINTS
                              for c in ('cmd', 'act')]
    missing = [c for c in need if c not in df.columns]
    if missing:
        sys.exit(f"{path}: missing columns {missing}")
    return df


def load_path_page(csv_path):
    """For a v1.9 *_track.csv, return the sibling *_path.csv (the planned
    waypoints, page 1) as a DataFrame, or None."""
    if not csv_path.endswith('_track.csv'):
        return None
    p = csv_path[:-len('_track.csv')] + '_path.csv'
    if not os.path.exists(p):
        return None
    dfp = pd.read_csv(p)
    return dfp if 'j1_path_deg' in dfp.columns and len(dfp) else None


def segments(df):
    """Contiguous runs of the same step value, in execution order (a looping
    program legitimately revisits the same label - don't groupby the label).
    Rows logged while no program step is active have step = NaN; they merge
    into IDLE segments. NOTE: jN_des_pos_deg is in a different convention
    than cmd/act (model vs wire degrees), so end error is measured as
    cmd - act at the segment's last sample instead."""
    step = df['step'].fillna('idle')
    sid = (step != step.shift()).cumsum()
    out = []
    for _, g in df.groupby(sid, sort=False):
        t = g['t_s'].to_numpy()
        name = str(step.loc[g.index[0]])
        short = name.split(':', 1)[-1]
        kind = 'IDLE' if name == 'idle' else \
            STEP_KIND.get(short[:1].upper(), '?')
        act = {j: g[f'{j}_act_pos_deg'].to_numpy() for j in JOINTS}
        cmd = {j: g[f'{j}_cmd_pos_deg'].to_numpy() for j in JOINTS}
        moved, peak_vel, travel = [], 0.0, 0.0
        for j in JOINTS:
            travel = max(travel, float(np.ptp(act[j])))
            if np.ptp(act[j]) > MOVED_DEG:
                moved.append(j.upper())
            if len(t) > 2:
                peak_vel = max(peak_vel,
                               float(np.max(np.abs(np.gradient(act[j], t)))))
        lag = max(float(np.max(np.abs(cmd[j] - act[j]))) for j in JOINTS)
        end_lag = max(float(abs(cmd[j][-1] - act[j][-1])) for j in JOINTS)
        out.append(dict(step=name, kind=kind, t0=t[0], t1=t[-1],
                        dur=t[-1] - t[0], moved=moved, peak_vel=peak_vel,
                        travel=travel, lag=lag, end_lag=end_lag))
    return out


def table(segs):
    hdr = (f"{'#':>3} {'step':<10} {'kind':<6} {'start s':>8} {'dur s':>7} "
           f"{'travel °':>9} {'peak °/s':>9} {'max lag °':>10} "
           f"{'end lag °':>10}  moved")
    lines = [hdr, '-' * len(hdr)]
    for i, s in enumerate(segs, 1):
        lines.append(
            f"{i:>3} {s['step']:<10} {s['kind']:<6} {s['t0']:>8.1f} "
            f"{s['dur']:>7.1f} {s['travel']:>9.1f} {s['peak_vel']:>9.1f} "
            f"{s['lag']:>10.2f} {s['end_lag']:>10.2f}  "
            f"{' '.join(s['moved']) or '-'}")
    move = [s for s in segs if s['kind'] not in ('DELAY', 'IDLE', '?')]
    if move:
        lines.append('-' * len(hdr))
        lines.append(
            f"    motion steps: {len(move)}   "
            f"worst lag {max(s['lag'] for s in move):.2f}°   "
            f"worst end lag {max(s['end_lag'] for s in move):.2f}°   "
            f"total motion {sum(s['dur'] for s in move):.1f}s "
            f"of {segs[-1]['t1']:.1f}s")
    return '\n'.join(lines)


def plot(df, segs, title, out_png, show, path_df=None):
    import matplotlib.pyplot as plt   # after the backend is chosen in main()
    t = df['t_s'].to_numpy()
    fig, (ax_p, ax_v, ax_e) = plt.subplots(
        3, 1, sharex=True, figsize=(14, 9), dpi=120,
        gridspec_kw=dict(height_ratios=[2.2, 1.2, 1.2], hspace=0.10))
    fig.patch.set_facecolor(SURFACE)

    for ax in (ax_p, ax_v, ax_e):
        ax.set_facecolor(SURFACE)
        ax.grid(True, color=GRID, linewidth=0.7)
        ax.tick_params(colors=MUTED, labelsize=8)
        for side in ('top', 'right'):
            ax.spines[side].set_visible(False)
        for side in ('left', 'bottom'):
            ax.spines[side].set_color(BASE)
        # step bands: neutral wash on non-motion steps, hairline boundaries
        for s in segs:
            if s['kind'] in ('DELAY', 'IDLE'):
                ax.axvspan(s['t0'], s['t1'], color=DELAY_WASH, zorder=0)
            else:
                ax.axvline(s['t0'], color=GRID, linewidth=0.7, zorder=0)

    for k, j in enumerate(JOINTS):
        act = df[f'{j}_act_pos_deg'].to_numpy()
        cmd = df[f'{j}_cmd_pos_deg'].to_numpy()
        ax_p.plot(t, act, color=SERIES[k], linewidth=1.6, label=j.upper())
        ax_v.plot(t, np.gradient(act, t), color=SERIES[k], linewidth=1.2)
        ax_e.plot(t, cmd - act, color=SERIES[k], linewidth=1.2)

    # v1.9 page 1 overlay: planned waypoints as dots on the actual traces
    # (same series hue, surface-colored ring so they read over the lines)
    if path_df is not None:
        tp = path_df['t_s'].to_numpy()
        m = (tp >= t[0]) & (tp <= t[-1])
        for k, j in enumerate(JOINTS):
            ax_p.plot(tp[m], path_df[f'{j}_path_deg'].to_numpy()[m], 'o',
                      color=SERIES[k], markersize=3.2,
                      markeredgecolor=SURFACE, markeredgewidth=0.6,
                      linestyle='none', zorder=4)
        ax_p.plot([], [], 'o', color=MUTED, markersize=3.2,
                  markeredgecolor=SURFACE, label='plan')

    # step labels along the top of the position panel (motion steps only).
    # A long looping run has hundreds of segments - label only bands wide
    # enough to read, upright when roomy, rotated when tight.
    span = max(1e-9, t[-1] - t[0])
    ylim = ax_p.get_ylim()
    ytxt = ylim[1] + 0.02 * (ylim[1] - ylim[0])
    for s in segs:
        if s['kind'] in ('DELAY', 'IDLE') or s['dur'] / span < 0.008:
            continue
        tight = s['dur'] / span < 0.03
        ax_p.text((s['t0'] + s['t1']) / 2, ytxt,
                  s['step'].split(':', 1)[-1], ha='center', va='bottom',
                  fontsize=7 if tight else 8, color=INK2,
                  rotation=90 if tight else 0)

    ax_p.set_ylabel("actual position  (°)", fontsize=9, color=INK2)
    ax_v.set_ylabel("actual velocity  (°/s)", fontsize=9, color=INK2)
    ax_e.set_ylabel("lag  cmd − act  (°)", fontsize=9, color=INK2)
    ax_e.set_xlabel("time  (s)", fontsize=9, color=INK2)
    ax_e.axhline(0.0, color=BASE, linewidth=0.9)
    ax_p.legend(loc='upper right', ncol=NUMJ, frameon=False, fontsize=8,
                labelcolor=INK2, columnspacing=1.2, handlelength=1.4)
    ax_p.set_title(title, fontsize=11, color=INK, loc='left', pad=22)

    fig.savefig(out_png, bbox_inches='tight', facecolor=SURFACE)
    print(f"saved {out_png}")
    if show:
        plt.show()
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[2])
    ap.add_argument('csv', nargs='?', help="motion log CSV - old single-page "
                    "or v1.9 *_track.csv (its *_path.csv sibling is "
                    "overlaid automatically) "
                    "(default: newest in ./motion_logs)")
    ap.add_argument('--show', action='store_true',
                    help="open an interactive window as well")
    ap.add_argument('--range', nargs=2, type=float, metavar=('T0', 'T1'),
                    help="only analyze/plot t_s in [T0, T1] seconds "
                    "(zoom into one loop of a long run)")
    args = ap.parse_args()

    path = args.csv
    if path is None:
        here = os.path.dirname(os.path.abspath(__file__))
        cands = sorted(c for c in glob.glob(os.path.join(
            here, 'motion_logs', 'motion_*.csv'))
            if not c.endswith('_path.csv'))
        if not cands:
            sys.exit("no motion_*.csv found in motion_logs/")
        path = cands[-1]
    if path.endswith('_path.csv'):
        # page 1 holds only planned waypoints - analyze page 2 instead
        track = path[:-len('_path.csv')] + '_track.csv'
        if not os.path.exists(track):
            sys.exit(f"{path} is the planned-waypoints page (no cmd/act "
                     f"data) and its {os.path.basename(track)} is missing")
        print(f"{os.path.basename(path)} is the planned-waypoints page; "
              f"analyzing {os.path.basename(track)} with it overlaid")
        path = track
    if not args.show:
        matplotlib.use('Agg')

    df = load(path)
    suffix = '_report'
    if args.range:
        t0, t1 = args.range
        df = df[(df['t_s'] >= t0) & (df['t_s'] <= t1)].reset_index(drop=True)
        if len(df) < 3:
            sys.exit(f"--range {t0} {t1}: no samples in window")
        suffix = f"_report_{t0:.0f}-{t1:.0f}s"
    segs = segments(df)
    txt = table(segs)
    print(f"\n{os.path.basename(path)}  —  {len(df)} samples, "
          f"{df['t_s'].iloc[-1]:.1f}s, "
          f"~{1.0 / max(1e-9, float(df['t_s'].diff().median())):.0f} Hz\n")
    print(txt)

    base = os.path.splitext(path)[0] + suffix
    with open(base + '.txt', 'w') as f:
        f.write(f"{os.path.basename(path)}\n{txt}\n")
    print(f"saved {base + '.txt'}")
    plot(df, segs, os.path.basename(path), base + '.png', args.show,
         path_df=load_path_page(path))


if __name__ == '__main__':
    main()
