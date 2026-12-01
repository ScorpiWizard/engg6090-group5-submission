#!/usr/bin/env python3
"""Section 3.5 figures from REAL run and calibration data (ENGG*6090 Group 5 report).

Makes in report/figures/:
  c5_maze_odometry.png (3.3 in)  dead-reckoned path of complete run 20261128-001132-auto
  c5_turn_accuracy.png (3.3 in)  gyro end heading minus command, 75 turn legs
  c5_redstop.png       (3.3 in)  encoder travel after the first red camera frame, 4 in-flight reds
  c5_wallfollow.png    (6.0 in)  followed-wall distance, inbound legs of run 20261128-000350-auto
  c5_tof_calib.png     (6.0 in)  ToF calibration 2026-11-24, raw vs true and residual
  c5_run_times.png     (6.0 in)  scored time, red wait and total of the complete runs

Reads only analysis/data/real/ (made by extract/extract.py and extract/extract_traces.py) and the
ToF calibration log (analysis/data/calib-log/ if present, else robot-sw/tools/robot-day/calib-log/).
Run: python3 report/analysis/c5_figures.py   (needs matplotlib; re-runs itself under
/usr/local/bin/python3.12 when the current python lacks it). run_all.py calls main().
"""
from __future__ import annotations

import csv
import json
import math
import os
import pathlib
import shutil
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent            # report/analysis
REAL = HERE / 'data' / 'real'
FIG = HERE.parent / 'figures' if HERE.name == 'analysis' else HERE / 'plots'   # report tree, or the hand-in data/ folder
TOF_NAME = '20261124-160348-tof.json'
TOF_LOGS = [HERE / 'data' / 'calib-log' / TOF_NAME]
PY_MPL = os.environ.get('MPL_PYTHON') or shutil.which('python3.12') or ''   # a Python with matplotlib

OI = dict(black='#000000', blue='#0072B2', orange='#E69F00', green='#009E73', verm='#D55E00',
          sky='#56B4E9', purple='#CC79A7', grey='#7F7F7F', yellow='#F0E442')
REF = dict(color='#7F7F7F', linestyle='--', linewidth=0.8)
DPI = 300


# ---------------------------------------------------------------- data helpers
def rcsv(name):
    with open(REAL / name, newline='') as f:
        return list(csv.DictReader(l for l in f if not l.startswith('#')))


def fnum(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def interp(ts, vs, t):
    import bisect
    i = bisect.bisect_left(ts, t)
    if i <= 0:
        return vs[0]
    if i >= len(ts):
        return vs[-1]
    f = (t - ts[i - 1]) / (ts[i] - ts[i - 1]) if ts[i] > ts[i - 1] else 0
    return vs[i - 1] + f * (vs[i] - vs[i - 1])


# ---------------------------------------------------------------- style
def setup():
    import matplotlib
    matplotlib.use('Agg')
    sys.path[:0] = [str(FIG), str(HERE)]   # _style.py lives in figures/ (report) or next to this file (hand-in)
    try:
        from _style import fig_style
        fig_style()
    except ImportError:
        import matplotlib.pyplot as plt
        plt.rcParams.update({'font.family': 'serif', 'font.serif': ['Times New Roman'], 'mathtext.fontset': 'stix',
                             'font.size': 9, 'axes.labelsize': 9, 'xtick.labelsize': 8, 'ytick.labelsize': 8,
                             'legend.fontsize': 8, 'axes.spines.top': False, 'axes.spines.right': False,
                             'legend.frameon': False, 'figure.facecolor': 'white', 'axes.facecolor': 'white'})
    from matplotlib import font_manager as fm
    path = fm.findfont(fm.FontProperties(family='Times New Roman'), fallback_to_default=False)
    if fm.FontProperties(fname=path).get_name() != 'Times New Roman':
        raise RuntimeError('Times New Roman does not resolve: ' + path)
    import matplotlib.pyplot as plt
    # exact print width: no tight bbox, constrained layout instead
    plt.rcParams.update({'savefig.bbox': None, 'figure.constrained_layout.use': True,
                         'figure.constrained_layout.h_pad': 0.02, 'figure.constrained_layout.w_pad': 0.02})
    return path


def save(fig, name):
    FIG.mkdir(exist_ok=True)
    out = FIG / name
    fig.savefig(out, dpi=DPI, facecolor='white')
    import matplotlib.pyplot as plt
    plt.close(fig)
    return out


# ---------------------------------------------------------------- 1. maze odometry
def fig_odometry(run='001132'):
    import matplotlib.pyplot as plt
    tr = [r for r in rcsv('analysis_format/maze_trace.csv') if r['run'] == run]
    t = [float(r['t_s']) for r in tr]; x = [float(r['x_mm']) / 1000 for r in tr]; y = [float(r['y_mm']) / 1000 for r in tr]
    legs = [r for r in rcsv('leg_times_real.csv') if r['run'] == run]
    t_split = max(float(r['done_s']) for r in legs if r['leg'] == 'after_inbound')
    grab = next(float(r['t_s']) for r in rcsv('grab_timing_real.csv') if r['run'] == run and r['state'] == 'started')
    fig, ax = plt.subplots(figsize=(2.7, 2.45))   # print width in App. 3.C
    ib = [i for i, tt in enumerate(t) if tt <= t_split]; rt = [i for i, tt in enumerate(t) if tt >= t_split]
    ax.plot([x[i] for i in ib], [y[i] for i in ib], color=OI['black'], lw=0.9, label='inbound')
    ax.plot([x[i] for i in rt], [y[i] for i in rt], color=OI['blue'], lw=0.9, ls=(0, (4, 1.5)), label='return')
    ax.plot(0, 0, marker='s', ms=5, mfc='white', mec=OI['black'], mew=0.9, ls='none', label='start', zorder=5)
    gx, gy = interp(t, x, grab), interp(t, y, grab)
    ax.plot(gx, gy, marker='*', ms=8, color=OI['verm'], ls='none', label='grab', zorder=5)
    seen = {}
    labels = {'in1': 'in1', 'in5': 'in5 light', 'in8': 'in8', 'rt8': 'rt8'}
    for r in legs:
        if r['kind'] != 'follow_wall' or not r['done_s']:
            continue
        td = float(r['done_s']); px, py = interp(t, x, td), interp(t, y, td)
        c = OI['black'] if r['leg'].startswith('in') else OI['blue']
        ax.plot(px, py, 'o', ms=2.4, color=c, zorder=4)
        if r['leg'] in labels and r['leg'] not in seen:
            seen[r['leg']] = (px, py)
    off = {'in1': (-4, 3, 'right'), 'in5': (4, -2, 'left'), 'in8': (-4, -8, 'right'), 'rt8': (-4, 2, 'right')}
    for k, (px, py) in seen.items():
        dx, dy, ha = off[k]
        ax.annotate(labels[k], (px, py), xytext=(dx, dy), textcoords='offset points', fontsize=8, ha=ha)
    ax.set_aspect('equal', adjustable='datalim')
    ax.set_xlim(-0.45, 2.1)   # room for the rt8 label at this print width
    ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
    ax.legend(loc='center', bbox_to_anchor=(0.56, 0.62), handlelength=1.8, borderaxespad=0.2, fontsize=8)
    return save(fig, 'c5_maze_odometry.png'), dict(end_xy=(x[-1], y[-1]), grab=(gx, gy))


# ---------------------------------------------------------------- 2. turn accuracy
def fig_turns(ax=None):
    import matplotlib.pyplot as plt
    import random
    rows = [r for r in rcsv('turn_trials_real.csv') if fnum(r['err_deg']) is not None]
    runs = []
    for r in rows:
        if r['run'] not in runs:
            runs.append(r['run'])
    totals = {r['run']: r for r in rcsv('run_totals_real.csv')}
    runs.sort(key=lambda k: float(totals[k]['duration_s']) * 0 + (0 if totals.get(k, {}).get('mode') == 'assisted' else 1) * 0 + list(totals).index(k) if k in totals else 99)
    rnd = random.Random(5)
    errs = [float(r['err_deg']) for r in rows]
    n = len(errs); mean = sum(errs) / n; sd = math.sqrt(sum((e - mean) ** 2 for e in errs) / (n - 1))
    order = sorted(runs, key=lambda k: k if not k.startswith('00') else '9' + k)  # chronological: 23xxxx (27th) before 00xxxx (28th UTC)
    own = ax is None
    if own:
        fig, ax = plt.subplots(figsize=(3.0, 2.1))
    ax.axhspan(mean - sd, mean + sd, color='#E8E8E8', lw=0, zorder=0)
    ax.axhline(mean, color=OI['black'], lw=0.6, zorder=1)
    for v in (-0.5, 0.5):
        ax.axhline(v, **REF, zorder=1)
    for big, mk, col, lab in ((False, 'o', OI['blue'], '90° turns'), (True, '^', OI['verm'], '180° turns')):
        xs, ys = [], []
        for r in rows:
            if (abs(float(r['command_deg'])) >= 135) != big:
                continue
            xs.append(order.index(r['run']) + rnd.uniform(-0.18, 0.18)); ys.append(float(r['err_deg']))
        ax.plot(xs, ys, mk, ms=3.2 if not big else 4, mfc=col if not big else 'white', mec=col, mew=0.7, ls='none',
                label='%s (n = %d)' % (lab, len(ys)), zorder=3, alpha=0.9)
    ax.set_xticks(range(len(order)))
    ax.set_xticklabels([k + ('\nassisted' if totals.get(k, {}).get('mode') == 'assisted' else '') for k in order])
    ax.set_xlim(-0.5, len(order) - 0.5)
    ax.set_xlabel('Run')
    ax.set_ylabel('Turn error, gyro-referenced (°)')
    lim = max(0.85, max(abs(e) for e in errs) + 0.1)
    ax.set_ylim(-lim, lim + 0.25)
    ax.text(len(order) - 0.45, 0.52, '±0.5° stop tolerance', fontsize=7.5, color=OI['grey'], ha='right', va='bottom')
    ax.text(-0.45, -lim + 0.04, 'mean %+.2f°, SD %.2f°, n = %d' % (mean, sd, n), fontsize=8, va='bottom')
    ax.legend(loc='upper left', ncol=2, handletextpad=0.2, columnspacing=0.8, borderaxespad=0.1)
    info = dict(n=n, mean=round(mean, 3), sd=round(sd, 3), max_abs=max(abs(e) for e in errs))
    return (save(fig, 'c5_turn_accuracy.png'), info) if own else info


# ---------------------------------------------------------------- 3. red-light stop
def fig_redstop(ax=None):
    import matplotlib.pyplot as plt
    tr = rcsv('trace_redstop.csv'); evs = rcsv('trace_redstop_events.csv')
    cols = [OI['black'], OI['blue'], OI['verm'], OI['green']]
    own = ax is None
    if own:
        fig, ax = plt.subplots(figsize=(3.0, 2.1))
    ends = []
    for i, e in enumerate(evs):
        run = e['run']; c = cols[i % len(cols)]
        pts = [(float(r['t_ms']), float(r['dist_mm'])) for r in tr if r['run'] == run]
        tss = [p[0] for p in pts]; ds = [p[1] for p in pts]
        ax.plot(tss, ds, color=c, lw=0.9, label='%s: %.1f mm' % (run, float(e['mm_at_standstill'])))
        tf, ts_ = float(e['fused_ms']), float(e['standstill_ms'])
        ax.plot(tf, interp(tss, ds, tf), 'o', ms=3.5, mfc='white', mec=c, mew=0.8, zorder=4)
        ax.plot(ts_, float(e['mm_at_standstill']), 's', ms=3.2, color=c, zorder=4)
        ends.append((ts_, float(e['mm_at_standstill']), c))
    ax.axvline(0, **REF)
    ax.text(8, -18, 'first raw\nred frame', fontsize=7.5, color=OI['grey'], va='bottom')
    lo, hi = min(z[1] for z in ends), max(z[1] for z in ends)
    ax.annotate('stopped %.0f-%.0f mm\nafter the first red frame' % (math.floor(lo), math.ceil(hi)), (720, hi + 1),
                xytext=(640, 50), fontsize=7.5, ha='center', va='bottom',
                arrowprops=dict(arrowstyle='-', color='black', lw=0.4, shrinkA=1, shrinkB=1))
    from matplotlib.lines import Line2D
    h, l = ax.get_legend_handles_labels()
    h += [Line2D([], [], marker='o', ms=3.5, mfc='white', mec='k', ls='none'),
          Line2D([], [], marker='s', ms=3.2, color='k', ls='none')]
    l += ['red confirmed (debounce)', 'standstill']
    ax.legend(h, l, loc='lower right', fontsize=7.5, handlelength=1.4, borderaxespad=0.1, labelspacing=0.25, frameon=True, framealpha=1, facecolor='white', edgecolor='none')
    ax.set_xlabel('Time from first raw red camera frame (ms)')
    ax.set_ylabel('Forward travel (mm)')
    ax.set_xlim(-300, 1000)
    ax.set_ylim(-22, 62)
    info = dict((e['run'], (e['fused_ms'], e['standstill_ms'], e['mm_at_standstill'])) for e in evs)
    return (save(fig, 'c5_redstop.png'), info) if own else info


def fig_turns_redstop():
    """Turn error (a) and red-light stop (b) side by side as one image for the report (single PNGs stay for the repo)."""
    import matplotlib.pyplot as plt
    fig, (a, b) = plt.subplots(1, 2, figsize=(6.3, 2.3))
    fig_turns(ax=a)
    info = fig_redstop(ax=b)
    for ax_, t in ((a, '(a)'), (b, '(b)')):
        ax_.set_title(t, loc='left', fontsize=9, pad=2)
    return save(fig, 'c5_turns_redstop.png'), info


# ---------------------------------------------------------------- 4. wall following
def fig_wallfollow():
    import matplotlib.pyplot as plt
    rows = rcsv('trace_wallfollow.csv')
    legs = []
    for r in rows:
        if not legs or legs[-1]['leg'] != r['leg']:
            legs.append(dict(leg=r['leg'], side=r['side'], target=float(r['target_mm']), rows=[]))
        legs[-1]['rows'].append(r)
    fig, ax = plt.subplots(figsize=(5.5, 2.02))   # print width in App. 3.C
    col = {'left': OI['black'], 'right': OI['blue']}
    used_all = []
    dropped = 0
    for g in legs:
        t = [float(r['t_s']) for r in g['rows']]
        t0, t1 = t[0], t[-1]
        ax.plot([t0, t1], [g['target'], g['target']], **REF, zorder=1)
        # honest trimming, no smoothing: drop samples in the last 0.3 s of a leg (robot leaving the wall
        # or reading a corner) and samples that jump > 40 mm from the previous kept sample
        seg_t, seg_d, used, prev = [], [], [], None
        for r in g['rows']:
            tt, dd = float(r['t_s']), fnum(r['dist_mm'])
            keep = (r['used'] == 'yes' and dd is not None and tt <= t1 - 0.3
                    and (prev is None or abs(dd - prev) <= 40))
            if keep:
                seg_t.append(tt); seg_d.append(dd); used.append(dd); prev = dd
            else:
                if r['used'] == 'yes':
                    dropped += 1
                if seg_t:
                    ax.plot(seg_t, seg_d, color=col[g['side']], lw=0.8); seg_t, seg_d = [], []
        if seg_t:
            ax.plot(seg_t, seg_d, color=col[g['side']], lw=0.8)
        used_all += used
        name = g['leg'] + ('' if used else '\n(side open)')
        ax.text((t0 + t1) / 2, 362, name, ha='center', va='bottom', fontsize=8)
        ax.axvspan(t0, t1, color='#F2F2F2', lw=0, zorder=0)
    from matplotlib.lines import Line2D
    ax.legend([Line2D([], [], color=OI['black'], lw=0.8), Line2D([], [], color=OI['blue'], lw=0.8), Line2D([], [], **REF)],
              ['left wall followed', 'right wall followed', 'target (250 mm; in4 240, in6 200)'],
              loc='lower center', ncol=3, bbox_to_anchor=(0.5, -0.02), borderaxespad=0.1, columnspacing=1.2)
    ax.set_ylim(150, 395)
    ax.set_yticks([150, 200, 250, 300, 350])
    ax.set_xlabel('Time from run start (s)')
    ax.set_ylabel('Axle centre to wall (mm)')
    ax.set_xlim(0, max(float(r['t_s']) for r in rows) + 1)
    return save(fig, 'c5_wallfollow.png'), dict(n=len(used_all), mean=round(sum(used_all) / len(used_all), 1), dropped=dropped)


# ---------------------------------------------------------------- 5. ToF calibration
def fig_tof():
    import matplotlib.pyplot as plt
    p = next((q for q in TOF_LOGS if q.exists()), None)
    if p is None:
        raise FileNotFoundError(TOF_NAME)
    j = json.load(open(p)); m = j['meas']; new = j['new']
    fig, (a, b) = plt.subplots(1, 2, figsize=(4.4, 1.69))   # drawn at its print width in 3.5.2
    st = {'left': ('o', OI['black']), 'front': ('s', OI['blue']), 'right': ('^', OI['verm'])}
    jit = {'left': -6, 'front': 0, 'right': 6}
    a.plot([60, 440], [60, 440], **REF, label='1:1')
    res = {}
    for s, (mk, c) in st.items():
        raw = [float(v) for v in m[s + '_raw']]; tru = [float(v) for v in m[s + '_true']]
        sc, off = new['tof.%s.scale' % s], new['tof.%s.offset_mm' % s]
        a.plot(tru, raw, mk, ms=4, mfc='white' if s != 'front' else c, mec=c, mew=0.8, ls='none', label=s)
        r = [sc * x + off - t for x, t in zip(raw, tru)]
        res[s] = [round(v, 2) for v in r]
        b.plot([t + jit[s] for t in tru], r, mk, ms=4, color=c, mfc='white' if s != 'front' else c, mec=c, mew=0.8, ls='-', lw=0.5)
    a.set_xlabel('Box distance (mm)'); a.set_ylabel('Raw ToF reading (mm)')
    a.set_xlim(60, 440); a.set_ylim(60, 440); a.set_aspect('equal', adjustable='box')
    a.set_xticks([100, 200, 300, 400]); a.set_yticks([100, 200, 300, 400])
    a.legend(loc='upper left', handletextpad=0.2, borderaxespad=0.1, labelspacing=0.15, fontsize=7.5)
    b.axhline(0, **REF)
    b.set_xlabel('Box distance (mm)'); b.set_ylabel('Residual (mm)')
    b.set_xticks([100, 200, 400]); b.set_xlim(60, 440)
    lim = max(2.0, max(abs(v) for r in res.values() for v in r) + 0.5)
    b.set_ylim(-lim, lim)
    b.text(0.98, 0.03, 'after per-sensor fit;\nn = 3 per sensor', transform=b.transAxes, ha='right', va='bottom', fontsize=7.5)
    for ax, L in ((a, 'a'), (b, 'b')):
        ax.set_title('(%s)' % L, loc='left', fontsize=9, fontweight='bold', pad=2)
    return save(fig, 'c5_tof_calib.png'), dict(src=str(p.name), resid=res)


# ---------------------------------------------------------------- 6. run times
def fig_run_times():
    import matplotlib.pyplot as plt
    rows = rcsv('run_totals_real.csv')
    auto = [r for r in rows if r['mode'] == 'auto']; ass = [r for r in rows if r['mode'] != 'auto']
    order = auto + ass
    fig, ax = plt.subplots(figsize=(6.0, 2.0))
    for i, r in enumerate(order):
        y = len(order) - 1 - i
        sc, rw, tot = float(r['scored_s']), float(r['red_wait_s']), float(r['duration_s'])
        rest = tot - sc - rw
        a = r['mode'] != 'auto'
        kw = dict(height=0.6, edgecolor='black', linewidth=0.5)
        ax.barh(y, sc, color='#BBBBBB' if a else OI['blue'], hatch='////' if a else None, **kw)
        if rw > 0:
            ax.barh(y, rw, left=sc, color=OI['verm'], **kw)
        ax.barh(y, rest, left=sc + rw, color='white', hatch='....' if not a else '////', **kw)
        ax.text(sc / 2, y, '%.1f s' % sc, ha='center', va='center', fontsize=8, color='white' if not a else 'black',
                bbox=dict(boxstyle='square,pad=0.15', fc='white', ec='none') if a else None, zorder=5)
        # totals sit right of the 180 s line so they never cross it
        ax.text(max(tot, 180) + 3, y, 'total %.1f s' % tot, ha='left', va='center', fontsize=8)
    lbl = [r['run'] + (' (assisted)' if r['mode'] != 'auto' else '') for r in order]
    ax.set_yticks(range(len(order))); ax.set_yticklabels(lbl[::-1])
    ax.axvline(180, **REF)
    ax.text(180, 1.0, '180 s limit', ha='center', va='bottom', fontsize=8, color=OI['grey'],
            transform=ax.get_xaxis_transform(), clip_on=False)
    ax.set_xlim(0, 250)
    ax.set_ylim(-0.5, len(order) - 0.5)
    ax.set_xlabel('Time (s)')
    from matplotlib.patches import Patch
    ax.legend([Patch(fc=OI['blue'], ec='black', lw=0.5), Patch(fc=OI['verm'], ec='black', lw=0.5),
               Patch(fc='white', ec='black', lw=0.5, hatch='....')],
              ['scored time', 'red-light wait', 'start and set-down (not scored)'],
              loc='upper center', bbox_to_anchor=(0.5, -0.32), ncol=3, borderaxespad=0)
    return save(fig, 'c5_run_times.png'), dict((r['run'], (r['scored_s'], r['red_wait_s'], r['duration_s'])) for r in order)


def main():
    try:
        import matplotlib  # noqa: F401
    except ImportError:
        if os.path.exists(PY_MPL) and os.path.realpath(sys.executable) != os.path.realpath(PY_MPL):
            subprocess.run([PY_MPL, str(pathlib.Path(__file__).resolve())], check=True)
            return None
        raise
    font = setup()
    out = {}
    for f in (fig_odometry, fig_turns, fig_redstop, fig_turns_redstop, fig_wallfollow, fig_tof, fig_run_times):
        path, info = f()
        out[path.name] = info
        print('%-22s %s' % (path.name, info))
    print('font:', font)
    return out


if __name__ == '__main__':
    main()
