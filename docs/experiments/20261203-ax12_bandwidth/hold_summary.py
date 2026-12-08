#!/usr/bin/env python3
"""Summarize hold runs of golem_sequence.py (phase13_h12.sh hold): one line per file.

The hold is the time from the first reset_overload call to the start of the set_position(50 mm) call,
GOLEM's grip-hold ticks at 5 Hz (25 by default). For the hold the line gives the aperture (gripper/state position)
as min, median and max in mm, the force estimate (gripper/state force, the mean of the two fingers'
Gripper.load_to_N) as min, median and max in N, the number of state messages with a force under
0.5 N (a finger without torque or off the object), the rate of state messages, and the highest servo
temperature in deg C. It also gives the aperture before the first call, the aperture at the first
reset_overload (GOLEM's 1 s wait after the close), the aperture that set_position(50 mm) returned, and
the median close and reset_overload times. States are timed from the start of the first call.

    python3 hold_summary.py data/phase13_h12/hold_left_*.json
"""
import json
import statistics
import sys


def summarize(path):
    d = json.load(open(path))
    calls, states, s = d['calls'], d['states'], d['summary']
    t0 = calls[0]['t']  # golem_sequence.py times the states from the start of its first call
    rel = [dict(c, start=c['t'] - t0, end=c['t'] - t0 + c['seconds']) for c in calls]
    first_reset = next(c for c in rel if c['name'] == 'reset_overload')
    squeeze = [c for c in rel if c['name'] == 'set_position'][1]
    hold = [x for x in states if first_reset['start'] <= x[0] < squeeze['start']]
    closed = [x for x in states if x[0] < first_reset['start']]
    ap = [x[1] for x in hold]
    f = [x[2] for x in hold]
    temp = [x[3] for x in states if len(x) > 3]
    med = lambda name: statistics.median(c['seconds'] * 1e3 for c in rel if c['name'] == name)
    return {
        'file': path.split('/')[-1],
        'force_request_n': s.get('force_request_n', 15.0),
        'start_mm': s.get('start_aperture_mm'),
        'closed_mm': round(closed[-1][1], 2) if closed else None,
        'hold_states': len(hold),
        'hold_rate_hz': round((len(hold) - 1) / (hold[-1][0] - hold[0][0]), 1) if len(hold) > 1 else 0.0,
        'hold_aperture_mm': [round(min(ap), 2), round(statistics.median(ap), 2), round(max(ap), 2)] if ap else None,
        'hold_force_n': [round(min(f), 2), round(statistics.median(f), 2), round(max(f), 2)] if f else None,
        'hold_states_under_0_5_n': sum(x < 0.5 for x in f),
        'squeeze_50_mm_returned': round(squeeze['actual_position'], 2),
        'max_temperature_c': max(temp) if temp else None,
        'close_median_ms': round(med('close'), 1),
        'reset_overload_median_ms': round(med('reset_overload'), 1),
        'failed_calls': sum(not c['success'] for c in rel),
    }


if __name__ == '__main__':
    for p in sys.argv[1:]:
        print(json.dumps(summarize(p)))
