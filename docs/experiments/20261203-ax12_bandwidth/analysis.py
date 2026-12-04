"""Numbers for 20261203-ax12_control_bandwidth.html from the runs in data/ (ax12_bench.py, ros_check.py).

    python3 docs/experiments/20261203-ax12_bandwidth/analysis.py      # print every number the page uses

Every function returns plain dicts and lists; build_page.py turns them into tables, figures and prose.
Times are in microseconds in the files and in milliseconds here unless a name ends in _us.
"""
from __future__ import annotations

import gzip
import json
import math
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DATA = HERE / 'data'
TICK_DEG = 300.0 / 1023.0          # AX-12 position unit (deg)
SPEED_UNIT_DEG_S = 0.111 * 6.0     # moving speed unit: 0.111 rpm = 0.666 deg/s
OVERLOAD_BIT = 0x20


def load(name):
    """A result file by its base name, e.g. 'bus_rdt0_motion' (.json or .json.gz)."""
    for path in (DATA / f'{name}.json.gz', DATA / f'{name}.json'):
        if path.exists():
            opener = gzip.open if path.suffix == '.gz' else open
            with opener(path, 'rt') as f:
                return json.load(f)
    raise FileNotFoundError(name)


def exists(name):
    return (DATA / f'{name}.json.gz').exists() or (DATA / f'{name}.json').exists()


def ms(summary):
    """Median, p99 and max of a summary in ms."""
    return {k: summary[f'{k}_us'] / 1e3 for k in ('median', 'p95', 'p99', 'max', 'mean')} | {'n': summary['n']}


# ------------------------------------------------------------------ bus, calls and loops

RDTS = (250, 50, 5, 0)


def bus():
    """Transaction latencies by return delay register value (read-only runs), and writes and cycles (motion runs)."""
    out = {'readonly': {}, 'motion': {}, 'blocking': {}}
    for rdt in RDTS:
        r = load(f'bus_rdt{rdt}_readonly')['results']
        out['readonly'][rdt] = {k: ms(v['summary']) | {'failures': v['failures'], 'cpu_ms': v['cpu_us_per_call'] / 1e3,
                                                       'samples_ms': np.array(v['samples_us']) / 1e3}
                                for k, v in r.items() if isinstance(v, dict) and 'summary' in v}
    for rdt in (250, 0):
        r = load(f'bus_rdt{rdt}_motion')['results']
        out['motion'][rdt] = {k: ms(v['summary']) | {'failures': v['failures'], 'cpu_ms': v['cpu_us_per_call'] / 1e3}
                              for k, v in r.items() if isinstance(v, dict) and 'summary' in v}
    for rdt, name in ((250, 'bus_rdt250_readonly_blocking'), (0, 'bus_rdt0_motion_blocking')):
        d = load(name)
        r = d['results']
        out['blocking'][rdt] = {k: ms(v['summary']) | {'failures': v['failures'], 'cpu_ms': v['cpu_us_per_call'] / 1e3}
                                for k, v in r.items() if isinstance(v, dict) and 'summary' in v}
        out['blocking'][rdt]['timeout_s'] = d['meta']['blocking_reads_s']
    return out


def calls():
    """Gripper method durations: {(code, rdt): {name: summary in ms}}."""
    out = {}
    for code in ('main', 'branch'):
        for rdt in (250, 0):
            r = load(f'calls_{code}_rdt{rdt}')['results']
            out[(code, rdt)] = {k: ms(v['summary']) | {'cpu_ms': (v.get('cpu_us_per_call') or 0) / 1e3}
                                for k, v in r.items() if isinstance(v, dict) and 'summary' in v}
    return out


LOOPS = (('loop_main_legacy_rdt250_100hz', 'main, 10-read state', 250, 100),
         ('loop_main_legacy_rdt0_100hz', 'main, 10-read state', 0, 100),
         ('loop_branch_read_rdt250_100hz', 'read_state', 250, 100),
         ('loop_branch_read_rdt0_100hz', 'read_state', 0, 100),
         ('loop_branch_read_rdt0_200hz', 'read_state', 0, 200),
         ('loop_branch_hold_rdt0_100hz_600s', 'read_state + SYNC_WRITE', 0, 100))


def loops():
    out = []
    for name, what, rdt, rate in LOOPS:
        if not exists(name):
            continue
        d = load(name)
        r = d['results']
        out.append({'name': name, 'what': what, 'rdt': rdt, 'rate': rate, 'duration_s': d['meta']['duration_s'],
                    'cycles': r['cycles'], 'scheduled': r['scheduled_periods'], 'missed': r['missed_periods'],
                    'errors': r['errors'], 'achieved_hz': r['achieved_rate_hz'],
                    'within': r['finished_within_period'], 'cpu': r['cpu_fraction_of_one_core'],
                    'cycle': ms(r['duration']), 'lateness': ms(r['start_lateness'])})
    return out


# ------------------------------------------------------------------ step responses

def finger_crank(ticks, finger, angles):
    """Crank angle from the parallel pose (deg, + opens) of a position in ticks; angles = bench --finger-angles."""
    l_par, r_par = angles[1], angles[4]
    return (l_par - ticks * TICK_DEG) if finger == 0 else (ticks * TICK_DEG - r_par)


def step_trials():
    """One record per trial and finger: time (ms), crank angle (deg), and the response metrics."""
    d = load('step_rdt0')
    angles = d['meta']['finger_angles']
    out = []
    for trial in d['results']['trials']:
        rows = np.array([r[:10] for r in trial['rows']], dtype=float)
        if len(rows) < 3:
            continue
        for finger in (0, 1):
            t = rows[:, finger] / 1e3
            pos = rows[:, 2 + finger]
            theta = finger_crank(pos, finger, angles)
            goal = finger_crank(trial['goal_left'] if finger == 0 else trial['goal_right'], finger, angles)
            start = theta[0]
            size = goal - start
            sgn = 1.0 if size >= 0 else -1.0
            progress = (theta - start) * sgn            # deg moved toward the goal
            moved = np.flatnonzero(np.abs(pos - pos[0]) >= 2)
            dead = float(t[moved[0]]) if moved.size else math.nan

            def reach(fraction):
                k = np.flatnonzero(progress >= fraction * abs(size))
                return float(t[k[0]]) if k.size else math.nan

            t20, t80, t90 = reach(0.2), reach(0.8), reach(0.9)
            # mean speed between 20 % and 80 % of the step (deg/s); steps of 10 deg and more
            slew = 0.6 * abs(size) / ((t80 - t20) / 1e3) if abs(size) >= 9 and t80 > t20 else math.nan
            nominal_start = finger_crank(trial['goal_left'] if finger == 0 else trial['goal_right'], finger, angles)
            nominal_start += -trial['size_deg'] if trial['direction'] == 'open' else trial['size_deg']
            load_raw = rows[:, 6 + finger]
            out.append({
                'speed': trial['speed'], 'torque': trial['torque_limit'], 'size': trial['size_deg'],
                'direction': trial['direction'], 'rep': trial['rep'], 'finger': finger,
                'overload': bool(trial['overload']), 'after_overload': trial.get('after_overload'),
                't_ms': t, 'theta': theta, 'progress': progress, 'step_deg': abs(size),
                'start_off_deg': float(abs(start - nominal_start)),
                'dead_ms': dead, 't20_ms': t20, 't80_ms': t80, 't90_ms': t90, 'slew_deg_s': slew,
                'd10': float(np.interp(10.0, t, progress)), 'd20': float(np.interp(20.0, t, progress)),
                'd50': float(np.interp(50.0, t, progress)),
                'final_err_deg': float(abs(goal - theta[-1])), 'final_err_ticks': float(abs(goal - theta[-1]) / TICK_DEG),
                'sampled_ms': float(t[-1]), 'n': len(t), 'sample_ms': float(np.median(np.diff(t))),
                'max_load': float(np.max(np.where(load_raw > 1023, load_raw - 1024, load_raw))),
            })
    return d['meta'], out


def register_updates(min_torque=400, size=30.0):
    """Intervals (ms) between changes of present position, speed and load while a servo moves (step run, speed 0)."""
    d = load('step_rdt0')
    iv = {'position': [], 'speed': [], 'load': []}
    for tr in d['results']['trials']:
        if tr['speed'] != 0 or tr['torque_limit'] < min_torque or tr['size_deg'] != size:
            continue
        rows = np.array([r[:12] for r in tr['rows']], dtype=float)
        for f in (0, 1):
            t = rows[:, f] / 1e3
            moving = rows[:, 8 + f] > 0
            for key, col in (('position', 2 + f), ('speed', 4 + f), ('load', 6 + f)):
                ch = np.flatnonzero((np.diff(rows[:, col]) != 0) & moving[1:]) + 1
                if len(ch) > 2:
                    iv[key] += list(np.diff(t[ch]))
    dt = [b[1] - a[1] for tr in d['results']['trials'] for a, b in zip(tr['rows'], tr['rows'][1:])]
    out = {k: {'n': len(v), 'median': float(np.median(v)), 'p10': float(np.percentile(v, 10)),
               'p90': float(np.percentile(v, 90))} for k, v in iv.items()}
    out['sample_ms'] = float(np.median(dt)) / 1e3
    return out


def step_table(records):
    """Median metrics per (speed, torque, size) over both fingers, both directions and the repetitions."""
    keys = sorted({(r['speed'], r['torque'], r['size']) for r in records})
    table = {}
    for k in keys:
        sel = [r for r in records if (r['speed'], r['torque'], r['size']) == k]
        med = lambda f: float(np.nanmedian([r[f] for r in sel]))  # noqa: E731
        rng = lambda f: (float(np.nanmin([r[f] for r in sel])), float(np.nanmax([r[f] for r in sel])))  # noqa: E731
        table[k] = {'n': len(sel), 'overloads': sum(r['overload'] for r in sel) // 2 if sel else 0,
                    'dead_ms': med('dead_ms'), 't90_ms': med('t90_ms'), 'slew_deg_s': med('slew_deg_s'),
                    'slew_range': rng('slew_deg_s'), 'dead_range': rng('dead_ms'),
                    'started_off': sum(r['start_off_deg'] > 3.0 for r in sel),
                    'd10': med('d10'), 'd20': med('d20'), 'd50': med('d50'), 'final_err_deg': med('final_err_deg'),
                    'final_err_ticks': med('final_err_ticks'), 'final_err_range': rng('final_err_ticks'),
                    't90_range': rng('t90_ms'), 'd10_range': rng('d10'), 'sample_ms': med('sample_ms'),
                    'max_load': med('max_load'), 'unreached': sum(math.isnan(r['t90_ms']) for r in sel)}
    return table


def mean_trace(records, speed, torque, size, finger=None, direction=None, grid_ms=None, reduce=np.mean):
    """Mean (or, with reduce=np.median, median) progress (deg) over the matching trials on a common time grid."""
    sel = [r for r in records if r['speed'] == speed and r['torque'] == torque and r['size'] == size
           and (finger is None or r['finger'] == finger) and (direction is None or r['direction'] == direction)]
    grid = np.arange(0.0, 400.0, 0.5) if grid_ms is None else grid_ms
    ys = [np.interp(grid, r['t_ms'], r['progress'], right=r['progress'][-1]) for r in sel]
    return grid, (reduce(ys, axis=0) if ys else None), len(sel)


# ------------------------------------------------------------------ sine tracking

def sine_fit(t_s, y, f):
    """Least-squares c + a sin(2 pi f t) + b cos(2 pi f t); returns amplitude, phase (deg), residual RMS."""
    w = 2 * math.pi * f
    X = np.column_stack([np.ones_like(t_s), np.sin(w * t_s), np.cos(w * t_s)])
    coef, *_ = np.linalg.lstsq(X, y, rcond=None)
    amp = float(math.hypot(coef[1], coef[2]))
    phase = float(math.degrees(math.atan2(coef[2], coef[1])))
    resid = y - X @ coef
    return amp, phase, float(np.sqrt(np.mean(resid ** 2))), float(coef[0])


TRACKS = (('track_s100_t200', 'A', 100, 200, 5.0), ('track_s0_t1023', 'B', 0, 1023, 5.0),
          ('track_s0_t200', 'C', 0, 200, 5.0), ('track_s0_t1023_a20', 'D', 0, 1023, 20.0))


def track(name):
    """Gain, phase and errors of each sine segment of one track run (first period skipped)."""
    d = load(name)
    meta, res = d['meta'], d['results']
    cols = res['columns']
    rows = res['rows']
    ci = {c: i for i, c in enumerate(cols)}
    segs = meta['segments']
    amp_cmd = meta['amplitude_mm']
    out = {'meta': meta, 'missed': res['missed_periods'], 'errors': res['errors'], 'n': len(rows), 'sines': [],
           'read_ms': float(np.median([r[ci['read_us']] for r in rows])) / 1e3,
           'write_ms': float(np.median([r[ci['write_us']] for r in rows])) / 1e3,
           'read_p99_ms': float(np.percentile([r[ci['read_us']] for r in rows], 99)) / 1e3}
    t0_seg = {}
    for r in rows:
        t0_seg.setdefault(r[ci['segment']], r[ci['scheduled_us']])
    for index, (seg_name, duration) in enumerate(segs):
        if not seg_name.startswith('sine_'):
            continue
        f = float(seg_name[5:-2])
        sel = [r for r in rows if r[ci['segment']] == index and r[ci['aperture_mm']] is not None]
        t = np.array([(r[ci['scheduled_us']] - t0_seg[index]) / 1e6 for r in sel])
        keep = t >= 1.0 / f                               # skip the first period
        y = np.array([r[ci['aperture_mm']] for r in sel])[keep]
        c = np.array([r[ci['command_mm']] for r in sel])[keep]
        ts = t[keep]
        amp, phase, resid, centre = sine_fit(ts, y, f)
        amp_c, phase_c, _, _ = sine_fit(ts, c, f)
        out['sines'].append({'f': f, 'gain': amp / amp_cmd, 'phase_deg': phase - phase_c,
                             'delay_ms': -(phase - phase_c) / 360.0 / f * 1e3, 'resid_mm': resid,
                             'rms_err_mm': float(np.sqrt(np.mean((y - c) ** 2))),
                             'max_err_mm': float(np.max(np.abs(y - c))), 'centre_mm': centre, 'n': int(keep.sum()),
                             't_s': ts, 'y': y, 'cmd': c})
    return out


def tracks():
    return {label: track(name) | {'speed': speed, 'torque': torque, 'amp': amp, 'name': name}
            for name, label, speed, torque, amp in TRACKS if exists(name)}


# ------------------------------------------------------------------ squeeze, ROS

def squeeze():
    if not exists('squeeze_noobject'):
        return None
    d = load('squeeze_noobject')
    res = d['results']
    trials = []
    for tr in res['trials']:
        rows = np.array([r[:12] for r in tr['rows']], dtype=float)
        loads = rows[:, 6:8]
        loads = np.where(loads > 1023, loads - 1024, loads)
        trials.append({'torque': tr['torque_limit'], 'overload': tr['overload'], 'after': tr['after'],
                       'end_pos': rows[-1, 2:4].astype(int).tolist(), 'end_load': loads[-1].astype(int).tolist(),
                       'max_load': loads.max(axis=0).astype(int).tolist(),
                       'moving_end': rows[-1, 8:10].astype(int).tolist()})
    return {'closed_goals': res['closed_goals'], 'start_goals': res['start_goals'], 'trials': trials,
            'angles': d['meta']['finger_angles']}


def ros(name):
    if not exists(name):
        return None
    d = load(name)
    rows = d['state_rows']
    t = np.array([r[0] for r in rows], dtype=float) / 1e6
    out = {'meta': d['meta'], 'phases': d['phases']}
    a, b = d['phases']['idle']
    ti = t[(t >= a / 1e6) & (t <= b / 1e6)]
    gaps = np.diff(ti) * 1e3
    out['idle'] = {'n': len(ti), 'rate_hz': (len(ti) - 1) / (ti[-1] - ti[0]) if len(ti) > 1 else math.nan,
                   'gap_median_ms': float(np.median(gaps)), 'gap_p99_ms': float(np.percentile(gaps, 99)),
                   'gap_max_ms': float(gaps.max())}
    if 'service_calls' in d:
        calls_ = d['service_calls']
        rt = np.array([c['round_trip_us'] for c in calls_]) / 1e3
        out['service'] = {'n': len(rt), 'median_ms': float(np.median(rt)), 'max_ms': float(rt.max()),
                          'min_ms': float(rt.min()), 'success': sum(c['success'] for c in calls_),
                          'calls': calls_}
        a, b = d['phases']['service']
        ts = t[(t >= a / 1e6) & (t <= b / 1e6)]
        g = np.diff(ts) * 1e3
        out['service']['state_gap_max_ms'] = float(g.max()) if len(g) else math.nan
    if 'published' in d:
        pub = np.array([[p[0] / 1e6, p[1], p[2]] for p in d['published']])
        pos = np.array([r[1] for r in rows], dtype=float)
        sines = []
        for f in sorted({p for p in pub[:, 1] if p > 0}):
            seg = pub[pub[:, 1] == f]
            t_start, t_end = seg[0, 0], seg[-1, 0]
            m = (t >= t_start + 1.0 / f) & (t <= t_end)
            ts = t[m] - t_start
            y = pos[m]
            amp, phase, resid, centre = sine_fit(ts, y, f)
            cm = (seg[:, 0] >= t_start + 1.0 / f)
            amp_c, phase_c, _, _ = sine_fit(seg[cm, 0] - t_start, seg[cm, 2], f)
            sines.append({'f': float(f), 'gain': amp / amp_c, 'phase_deg': phase - phase_c,
                          'delay_ms': -(phase - phase_c) / 360.0 / f * 1e3, 'n_state': int(m.sum()),
                          'state_rate_hz': (m.sum() - 1) / (ts[-1] - ts[0]) if m.sum() > 1 else math.nan})
        out['stream'] = sines
    return out


def main():
    b = bus()
    print('bus, read-only (median / p99 / max ms, failures, cpu ms)')
    for rdt in RDTS:
        for k, v in b['readonly'][rdt].items():
            print(f'  rdt {rdt:3d} {k:22s} {v["median"]:.3f} / {v["p99"]:.3f} / {v["max"]:.3f}  n {v["n"]} '
                  f'fail {v["failures"]} cpu {v["cpu_ms"]:.3f}')
    for rdt in (250, 0):
        for k, v in b['motion'][rdt].items():
            print(f'  motion rdt {rdt:3d} {k:28s} {v["median"]:.3f} / {v["p99"]:.3f} / {v["max"]:.3f}  '
                  f'fail {v["failures"]} cpu {v["cpu_ms"]:.3f}')
        for k, v in b['blocking'][rdt].items():
            if isinstance(v, dict):
                print(f'  blocking rdt {rdt:3d} {k:26s} {v["median"]:.3f} / {v["p99"]:.3f} / {v["max"]:.3f}  '
                      f'fail {v["failures"]} cpu {v["cpu_ms"]:.3f}')
    c = calls()
    print('calls (median / p99 / max ms)')
    for key, v in c.items():
        for k, s in v.items():
            print(f'  {key[0]:6s} rdt {key[1]:3d} {k:34s} {s["median"]:.3f} / {s["p99"]:.3f} / {s["max"]:.3f} n {s["n"]}')
    print('loops')
    for r in loops():
        print(f"  {r['name']:36s} cycles {r['cycles']} sched {r['scheduled']} missed {r['missed']} err {r['errors']} "
              f"{r['achieved_hz']} Hz within {r['within']} cpu {r['cpu']} cycle {r['cycle']['median']:.3f}/"
              f"{r['cycle']['p99']:.3f}/{r['cycle']['max']:.3f} late p99 {r['lateness']['p99']:.3f}")
    if exists('step_rdt0'):
        meta, rec = step_trials()
        tab = step_table(rec)
        print('step (median over fingers, directions, reps)')
        for k, v in tab.items():
            print(f'  speed {k[0]:4d} torque {k[1]:4d} size {k[2]:4.0f}: n {v["n"]} overloads {v["overloads"]} '
                  f'dead {v["dead_ms"]:.1f} {v["dead_range"]} t90 {v["t90_ms"]:.1f} {v["t90_range"]} '
                  f'slew {v["slew_deg_s"]:.0f} {v["slew_range"]} deg/s off {v["started_off"]} '
                  f'd10 {v["d10"]:.2f} d20 {v["d20"]:.2f} d50 {v["d50"]:.2f} err {v["final_err_ticks"]:.1f} ticks '
                  f'{v["final_err_range"]} unreached {v["unreached"]} dt {v["sample_ms"]:.2f} load {v["max_load"]:.0f}')
        for r in rec:
            if r['overload'] and r['finger'] == 0:
                print('  overload', r['speed'], r['torque'], r['size'], r['direction'], r['rep'], r['after_overload'])
    for label, tr in tracks().items():
        print(f"track {label} speed {tr['speed']} torque {tr['torque']} amp {tr['amp']}: missed {tr['missed']} "
              f"errors {tr['errors']} n {tr['n']} read {tr['read_ms']:.2f} (p99 {tr['read_p99_ms']:.2f}) "
              f"write {tr['write_ms']:.2f} ms")
        for s in tr['sines']:
            print(f"   {s['f']:4.1f} Hz gain {s['gain']:.3f} phase {s['phase_deg']:7.1f} deg delay {s['delay_ms']:6.1f} ms "
                  f"rms err {s['rms_err_mm']:.2f} max {s['max_err_mm']:.2f} resid {s['resid_mm']:.2f} n {s['n']}")
    sq = squeeze()
    if sq:
        print('squeeze', sq['closed_goals'], sq['start_goals'])
        for tr in sq['trials']:
            print('  ', tr)
    for name in ('ros_main', 'ros_branch'):
        r = ros(name)
        if r:
            print(name, r['idle'], r.get('service', {}).get('median_ms'), r.get('stream'))


if __name__ == '__main__':
    main()
