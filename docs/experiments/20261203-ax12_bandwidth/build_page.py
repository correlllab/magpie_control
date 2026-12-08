#!/usr/bin/env python3
"""Build 20261203-ax12_control_bandwidth.html: bus timing and control bandwidth of the MAGPIE gripper's AX-12 servos,
from the runs in data/ (ax12_bench.py and ros_check.py on wxie-pc, 2026-12-03; numbers by analysis.py).

    python3 docs/experiments/20261203-ax12_bandwidth/build_page.py

Needs numpy and matplotlib. The page style and the LaTeX renderer are the hand repository's scripts/docs/retro_style.py
and texsvg.py (HAND_DOCS, default ~/Programs/hand/scripts/docs); formulas already in texsvg_cache.json need no TeX.
"""
from __future__ import annotations

import atexit
import base64
import html
import io
import json
import math
import os
import re
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analysis as A  # noqa: E402
import hold_summary as HS  # noqa: E402

HAND_DOCS = Path(os.environ.get('HAND_DOCS', Path.home() / 'Programs/hand/scripts/docs'))
sys.path.insert(0, str(HAND_DOCS))
import retro_style  # noqa: E402
import texsvg  # noqa: E402

OUT = HERE / '20261203-ax12_control_bandwidth.html'
TEMPLATE = HERE / 'page.template.html'
TEX_CACHE = HERE / 'texsvg_cache.json'
TEX_RE = re.compile(r"\\\[(.+?)\\\]|\\\((.+?)\\\)", re.S)
TITLE = "Bus timing and control bandwidth of the MAGPIE gripper's AX-12 servos"
DATE = '2026-12-03'
REPO = 'https://github.com/correlllab/magpie_control'

# Figure colours (dataviz reference palette, light mode): categorical slots in order, and blue ramp steps for
# ordered series (checked with validate_palette.js; ordinal ramps start no lighter than step 250).
CAT = ['#257de0', '#f47230', '#00b894', '#f2a600']
RAMP5 = ['#84b9f3', '#519ced', '#257de0', '#1b64be', '#0f4a96']
RAMP4 = ['#84b9f3', '#338ced', '#1b64be', '#0e3d7e']
INK, INK2, GRID = '#191919', '#666666', '#e7e7e7'

plt.rcParams.update({
    'font.family': 'serif', 'font.serif': ['Times New Roman', 'TeX Gyre Termes', 'Nimbus Roman', 'DejaVu Serif'],
    'mathtext.fontset': 'stix', 'font.size': 10, 'axes.titlesize': 10, 'axes.labelsize': 10,
    'axes.edgecolor': INK, 'axes.labelcolor': INK, 'axes.linewidth': 0.8, 'xtick.color': INK, 'ytick.color': INK,
    'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.6, 'axes.spines.top': False,
    'axes.spines.right': False, 'legend.frameon': False, 'legend.fontsize': 9, 'figure.dpi': 150,
    'savefig.dpi': 150, 'lines.linewidth': 1.5,
})


# ------------------------------------------------------------------ helpers

def esc(s):
    return html.escape(str(s), quote=False)


def code(s):
    return f'<code>{esc(s)}</code>'


def and_join(items):
    items = [str(x) for x in items]
    return items[0] if len(items) == 1 else ', '.join(items[:-1]) + ' and ' + items[-1]


def f1(v):
    return f'{v:.1f}'


def f2(v):
    return f'{v:.2f}'


def table(head, rows, num=(), caption=None):
    th = ''.join(f'<th{" class=n" if i in num else ""}>{h}</th>' for i, h in enumerate(head))
    tr = ''.join('<tr>' + ''.join(f'<td{" class=n" if i in num else ""}>{c}</td>' for i, c in enumerate(r)) + '</tr>'
                 for r in rows)
    cap = f'<caption>{caption}</caption>' if caption else ''
    return f'<div class="tw"><table>{cap}<thead><tr>{th}</tr></thead><tbody>{tr}</tbody></table></div>'


def png(fig):
    buf = io.BytesIO()
    fig.savefig(buf, format='png', bbox_inches='tight', facecolor='white')
    plt.close(fig)
    return 'data:image/png;base64,' + base64.b64encode(buf.getvalue()).decode()


def figure(uri, alt, caption):
    return f'<figure><img src="{uri}" alt="{esc(alt)}"><figcaption>{caption}</figcaption></figure>'


def render_tex(text):
    items = [((m.group(1) if m.group(1) is not None else m.group(2)).strip(), m.group(1) is not None)
             for m in TEX_RE.finditer(text)]
    if not items:
        return text
    svgs = iter(texsvg.render(items, cache_path=TEX_CACHE))
    return TEX_RE.sub(lambda m: next(svgs), text)


def state_key(d):
    """The two-servo state entry of a bus run (named snapshot_two_servos in the first read-only runs)."""
    return d['state_two_servos'] if 'state_two_servos' in d else d['snapshot_two_servos']


def label_end(ax, x, y, text, color=INK, dx=4, **kw):
    ax.annotate(text, (x, y), xytext=(dx, 0), textcoords='offset points', va='center', fontsize=9, color=color, **kw)


# ------------------------------------------------------------------ figures

def fig_bus(b):
    fig, ax = plt.subplots(figsize=(6.4, 3.0))
    for rdt, color in zip(A.RDTS, RAMP4[::-1]):
        s = np.sort(state_key(b['readonly'][rdt])['samples_ms'])
        y = np.arange(1, len(s) + 1) / len(s)
        ax.step(s, y, where='post', color=color, label=f'{2 * rdt} µs (register {rdt})')
        i = int(0.25 * len(s))
        label_end(ax, s[i], y[i], f'{2 * rdt} µs', color=INK, dx=-38 if rdt == 0 else 4)
    ax.set_xlim(0, 4.5)
    ax.set_ylim(0, 1.02)
    ax.set_xlabel('Two-servo state read latency (ms)')
    ax.set_ylabel('Cumulative fraction of reads')
    ax.legend(title='Return delay', loc='upper left')
    return png(fig)


# ------------------------------------------------------------------ sections

def lede(c, loops, tab, rm, a_x, b_x, holds):
    hold = next(r for r in loops if r['name'] == 'loop_branch_hold_rdt0_100hz_600s')
    br250, br0 = c[('branch', 250)], c[('branch', 0)]
    assert hold['missed'] == 0 and hold['errors'] == 0
    return (
        f"A 100 Hz loop that read both servos of the MAGPIE gripper and wrote both goals ran for 10 minutes "
        f"without a missed period or a failed transaction. The new {code('read_state')} reads both AX-12 servos "
        f"in {br250['read_state']['median']:.1f} ms, or {br0['read_state']['median']:.1f} ms at return delay 0, "
        f"and one SYNC_WRITE sends both goals in {br250['command_aperture_1mm']['median']:.2f} ms. Through ROS a "
        f"5 mm {code('set_position')} call took {rm['service']['median_ms']:.0f} ms, about 7 calls a second, "
        f"because the service sleeps 11 ms per servo tick of travel. Once moving, a finger's crank turned "
        f"{tab[(100, 200, 30.0)]['slew_deg_s'] * 0.01:.2f}° per 10 ms at speed 100 and torque limit 200 and "
        f"{tab[(0, 1023, 30.0)]['slew_deg_s'] * 0.01:.1f}° at torque limit 1023. A 5 mm aperture sine was followed "
        f"with a gain above 0.71 up to {a_x:.1f} Hz at those limits and up to {b_x:.1f} Hz at torque limit "
        f"1023. The node's services and topics keep their names and types. On both grippers of the lab's Unitree "
        f"H1-2, GOLEM's sequence of service calls ran without a failure (Section 9). During its grip-hold ticks the "
        f"force estimate was {holds['c15']:.1f} N per finger at GOLEM's 15 N, against {holds['m15']:.1f} N with "
        f"origin/main. By default the node now publishes its state at 50 Hz with no speed limit, and aperture goals "
        f"can be streamed on a new topic.")


def terms():
    items = [
        ('AX-12', "the ROBOTIS Dynamixel AX-12A servo, two per gripper (ids 1, left finger, and 2, right). "
                  "Protocol 1.0 on a half-duplex TTL bus at 1 Mbit/s. An OpenRB-150 board with its stock "
                  "USB-to-Dynamixel firmware bridges USB 2.0 full speed to the bus."),
        ('Return delay', "register 5 of each servo, the wait between the end of an instruction packet and the "
                         "start of the servo's status packet, in units of 2 µs. Factory value 250 (500 µs). "
                         "It is stored in EEPROM and survives power cycles."),
        ('Transaction latency', "wall time from the start of a dynamixel-sdk call to its return, measured with "
                                f"{code('time.perf_counter_ns')} on wxie-pc (Ubuntu 22.04, kernel 6.8, Python 3.10, "
                                "dynamixel-sdk 3.7.31). Reported as the median and p99 (99th percentile, nearest rank) "
                                "of n calls made back to back."),
        ('State read', f"{code('Ax12.read_state')}: one READ of the 11 bytes at addresses 36 to 46 of one servo "
                       "(present position, speed, load, voltage, temperature, registered and moving flags). "
                       "A two-servo state read is one state read per servo."),
        ('SYNC_WRITE', "one broadcast instruction packet that sets the goal positions of both servos. The servos "
                       "send no status packet, so the call returns when the packet is written to the port."),
        ('Acknowledged write', "a WRITE to one servo, which answers with a status packet."),
        ('Cycle', "a two-servo state read followed by one SYNC_WRITE."),
        ('Fixed-rate loop', "cycles started on a monotonic deadline every 1/f s. A period whose deadline passes "
                            "before the previous cycle ends is missed and skipped. The achieved rate is the "
                            "number of cycles over the run time. The CPU fraction is the process CPU time "
                            f"({code('time.process_time')}) over the wall time, in cores."),
        ('Servo position q', "0 to 1023 ticks over 300°: one tick is 0.293°."),
        ('Crank angle θ', r"the angle of a finger's crank from the parallel pose, in degrees, positive when the "
                          r"finger opens: \(\theta_\mathrm{L} = \theta_{\mathrm{L},90} - \tfrac{300}{1023}\,q_\mathrm{L}\) "
                          r"and \(\theta_\mathrm{R} = \tfrac{300}{1023}\,q_\mathrm{R} - \theta_{\mathrm{R},90}\). The "
                          r"calibration angles of this gripper are \(\theta_{\mathrm{L},90} = 148.4^\circ\) and "
                          r"\(\theta_{\mathrm{R},90} = 145.2^\circ\)."),
        ('Aperture a', r"the distance between the pads in mm, from the kinematic model in "
                       f"{code('gripper.py')}: " + r"\[a = \sum_{i \in \{\mathrm{L},\mathrm{R}\}} "
                       r"\left(45\sin\theta_i + 13.68\right)\ \mathrm{mm}.\]" + " Near 60 mm one tick of one "
                       "servo moves the aperture by about 0.21 mm."),
        ('Torque limit', "register 34, 0 to 1023: the fraction of the maximum torque that the motor may apply. "
                         "By the AX-12A manual the stall torque is 1.5 N·m at 12 V. The node's default was 200 until "
                         "commit 7eb04f3 and is 600 since."),
        ('Moving speed', "register 32: one unit is 0.111 rpm (0.666 °/s); 0 removes the limit. The node's "
                         "default was 100 (66.6 °/s) until commit ae739ff and is 0 since."),
        ('Step response metrics', "a step is a change of both goals by one SYNC_WRITE. It is sampled by "
                                  "back-to-back state reads, one sample of both servos every 1.0 to 2.0 ms (median "
                                  "1.4 ms). The dead time is the time of the first sample at least 2 ticks (0.59°) "
                                  "from the start. The displacement d(t) is the crank angle moved toward the goal "
                                  "t ms after the write. \\(t_{90}\\) is the time to 90 % of the step. The slew "
                                  "speed is the mean angular speed between 20 % and 80 % of a step of 10° or more. "
                                  "The final error is the distance from the goal at the end of the sampling, in "
                                  "ticks."),
        ('Overload alarm', "bit 5 (0x20) of a status packet's error byte. The AX-12A manual defines it as the "
                           "load exceeding what the torque limit can control. Register 18 (alarm shutdown) is 36 "
                           "on these servos, so an overload or overheating alarm turns the torque off."),
        ('Sine tracking', r"the aperture command \(a_c(t) = c + A\sin 2\pi f t\) is sent at 100 Hz. The measured "
                          r"aperture is fitted by least squares with \(c' + \alpha\sin 2\pi f t + \beta\cos 2\pi f t\) "
                          r"after the first period. The gain is \(G = \sqrt{\alpha^2+\beta^2}/A\), the phase "
                          r"\(\varphi = \operatorname{atan2}(\beta, \alpha)\) in degrees (negative is a lag) and the "
                          r"delay \(\tau = -\varphi/(360 f)\)."),
        ('origin/main', "commit f215020 of correlllab/magpie_control, the main branch before pull requests 4 and 5 "
                        "were merged as 3208df6 and f3743e5 on 2026-12-08. GOLEM pins it as its submodule."),
        ('H1-2 and pc4', "the lab's Unitree H1-2 humanoid, which has a MAGPIE gripper on each arm, and its onboard "
                         "computer pc4 (kernel 6.5.2-rt8, Python 3.10.12, dynamixel-sdk 3.7.31)."),
        ('State rate', f"messages of {code('gripper/state')} received by the client per second. In Section 9 it "
                       "is the number of messages less one over the time from the first to the last."),
        ('Force request', f"the value in N passed to the {code('set_force')} service. {code('Gripper.set_force')} "
                          f"converts half of it, capped at 16.1 N, to each finger's torque limit with "
                          f"{code('Gripper.N_to_load')}: 15 N gives 341 and 25.7 N gives 601."),
        ('Force estimate', f"the {code('force')} field of {code('gripper/state')} in N per finger: the mean over the "
                           f"two fingers of {code('Gripper.load_to_N')} of the present load. A present load of 600 "
                           f"gives 12.83 N."),
        ('Grip-hold tick', f"one step of GOLEM's grip-hold loop at 5 Hz ({code('golem_skills/base.py')}): a "
                           f"{code('reset_overload')} call, then a {code('close')} call, each with a timeout of "
                           f"0.15 s. A hold is the time from the first {code('reset_overload')} call to the start of "
                           f"the {code('set_position')} call that ends the ticks."),
        ('Overload errors logged', f"the lines {code('[RxPacketError] Overload error!')} in the node's log. "
                                   f"{code('Ax12.check_error')} prints the dynamixel-sdk's message for every status "
                                   f"packet that has an error bit set."),
    ]
    return '<dl>' + ''.join(f'<dt>{k}</dt><dd>{v}</dd>' for k, v in items) + '</dl>'


def changes():
    rows = [
        (code('Ax12.read_state()'), code('ax12.py'), 'one READ, 11 bytes',
         'present position, speed, load, voltage, temperature and moving flag of one servo, with timestamps'),
        (code('Ax12.sync_write_goal_positions(goals)'), code('ax12.py'), 'one SYNC_WRITE, no reply',
         'goal positions of several servos'),
        (code('Gripper.read_state()'), code('gripper.py'), 'two READ',
         f'aperture and force with the conversions of {code("get_aperture")} and {code("get_force")}, '
         'per finger and raw registers'),
        (code('Gripper.command_aperture(mm)'), code('gripper.py'), 'one SYNC_WRITE',
         'clamps to 0 to 106 mm and to the calibrated finger range, returns without waiting'),
        (code('Gripper.command_positions(left, right)'), code('gripper.py'), 'one SYNC_WRITE',
         'the same for servo positions'),
        (code('gripper/command_aperture'), code('gripper_node.py'), 'one SYNC_WRITE per message',
         f'new topic, {code("std_msgs/Float64")} in mm; each value is sent on arrival'),
        (code('state_rate_hz'), code('gripper_node.py'), '',
         'new parameter, the rate of the state timer; default 10 Hz, the rate before, and 50 Hz since commit '
         'ae739ff'),
        (code('dxl_setup timing'), code('dxl_setup.py'), '',
         'prints and sets the return delay of each servo'),
    ]
    tab = table(['Addition', 'File', 'Bus transactions', 'Purpose'], rows,
                caption='Table 1.1. Additions in commit 37626d7 of the pull request.')
    return (
        f"<p>The pull request adds functions to the driver, and a topic and a parameter to the node (Table 1.1). "
        f"The node's state callback now builds {code('gripper/state')} from one {code('read_state')} call, two "
        f"transactions, where it made 10 reads before. Its {code('is_moving')} field is now true while either "
        f"servo's moving flag is set; on origin/main it was always false. All callbacks of the node, the new "
        f"one included, run one at a time on its single-threaded executor.</p>{tab}"
        f"<p>Later commits (3c788b7, b0ed1da, 8dcef27) change existing behaviour, as the gripper's users asked. "
        f"{code('set_goal_aperture(record_load=False)')}, which the {code('set_position')} service calls, sends "
        f"both goals in one SYNC_WRITE. It returns when the fingers reach the goal or have stopped for 0.1 s, at "
        f"the latest after the sleep of 11 ms per servo tick it took before. {code('open')} and {code('close')} "
        f"send their two goals in one packet. {code('set_force')} converts newtons with "
        f"{code('Gripper.set_force')}, so 15 N gives a torque limit of 341, where the factor of 10 gave 150. "
        f"{code('reset_overload')} restores the limit set last, where it wrote 200. "
        f"{code('tests/grasp_hold.py')} keeps a grasp at a set force (Section 10, item 1). Commit 7eb04f3 raises "
        f"the node's default torque limit from 200 to 600, 12.8 N per finger by {code('Gripper.load_to_N')}. It "
        f"also makes {code('reset_parameters')} write the node's {code('default_speed')} and "
        f"{code('default_torque')}, and {code('reset_overload')} the node's {code('default_speed')} with the limit "
        f"set last. Commit ae739ff lowers the default moving speed from 100 to 0, which removes the speed limit, "
        f"and raises the default state rate from 10 to 50 Hz. {code('tests/test_gripper_node.py')} (2b73a44) "
        f"starts the node over a simulated bus and calls its services as GOLEM does.</p>"
        f"<p>GOLEM pins this repository as the submodule {code('core_ws/src/magpie_control')} at f215020, the "
        f"base of this branch. Its {code('golem_bringup/launch/h12/h12_grippers.launch.py')} starts one node per "
        f"arm under {code('/left')} and {code('/right')}, with the port and calibration parameters. Its skills "
        f"({code('golem_skills/base.py')}) call {code('set_position')}, {code('set_force')}, {code('open')}, "
        f"{code('close')} and {code('reset_overload')}, and read {code('position')} from {code('state')}. "
        f"Their names, types and parameters did not change; their behaviour changed as the previous paragraph "
        f"describes. GOLEM's sequence of calls ran against the node without a failure on wxie-pc (Section 7, "
        f"Table 7.2) and on the H1-2 (Section 9). <a href=\"{GOLEM_PR}\">correlllab/GOLEM#97</a> moves the "
        f"submodule to f3743e5, the merge of both pull requests.</p>")


def bus_section(b):
    r250, r0 = b['motion'][250], b['motion'][0]
    rows = []
    names = (('read2_position', 'Read of 2 bytes (present position)'),
             ('read11_state', 'State read of one servo (11 bytes)'),
             ('state_two_servos', 'Two-servo state read'),
             ('sync_write_hold', 'SYNC_WRITE of both goals'),
             ('write2_ack_hold', 'Acknowledged write of 2 bytes'),
             ('cycle_state_and_sync_write', 'Cycle: two-servo state read and SYNC_WRITE'))
    for key, label in names:
        a, z = r250[key], r0[key]
        rows.append((label, f"{a['median']:.2f}", f"{a['p99']:.2f}", f"{z['median']:.2f}", f"{z['p99']:.2f}",
                     f"{a['cpu_ms']:.2f}", f"{z['cpu_ms']:.2f}"))
    tab = table(['Transaction', '500 µs median (ms)', '500 µs p99 (ms)', '0 µs median (ms)', '0 µs p99 (ms)',
                 '500 µs CPU (ms)', '0 µs CPU (ms)'], rows, num=(1, 2, 3, 4, 5, 6),
                caption='Table 2.1. Transaction latency at return delay 500 µs (factory) and 0 µs, with both '
                        'servos holding their position under torque. n = 2000 per row, 0 failed transactions. CPU '
                        'is the process CPU time per call.')
    ro = {rdt: state_key(b['readonly'][rdt]) for rdt in A.RDTS}
    bl0 = b['blocking'][0]
    fig = figure(fig_bus(b), 'Cumulative distributions of the two-servo state read latency at four return delays',
                 'Figure 2.1. Latency of the two-servo state read at return delay register 250, 50, 5 and 0 '
                 '(500, 100, 10 and 0 µs), servos idle, n = 2000 each.')
    return (
        f"<p>Lowering the return delay from 500 µs to 0 cut the median two-servo state read from "
        f"{ro[250]['median']:.2f} ms to {ro[0]['median']:.2f} ms (Figure 2.1). The p99 fell from "
        f"{ro[250]['p99']:.2f} to {ro[0]['p99']:.2f} ms. At 100 µs and 10 µs the median was "
        f"{ro[50]['median']:.2f} and {ro[5]['median']:.2f} ms. All 16,000 reads of the sweep succeeded. "
        f"The latencies fell on steps about 0.5 ms apart.</p>"
        f"<p>Table 2.1 lists every transaction type. A SYNC_WRITE returned in {r250['sync_write_hold']['median']:.2f} "
        f"ms and used {1e3 * r250['sync_write_hold']['cpu_ms']:.0f} µs of CPU time, because no status packet is "
        f"awaited. A cycle took {r250['cycle_state_and_sync_write']['median']:.2f} ms at the factory delay and "
        f"{r0['cycle_state_and_sync_write']['median']:.2f} ms at 0 µs. The SDK polls the port while it waits "
        f"for a reply, so a read uses about as much CPU time as wall time.</p>"
        f"<p>With a blocking serial read (timeout {bl0['timeout_s']} s) the CPU time of a two-servo state read "
        f"fell from {r0['state_two_servos']['cpu_ms']:.2f} to {bl0['state_two_servos']['cpu_ms']:.2f} ms at "
        f"return delay 0. Its latency rose from {r0['state_two_servos']['median']:.2f} to "
        f"{bl0['state_two_servos']['median']:.2f} ms. The polling reads were kept in the pull request.</p>"
        f"{tab}{fig}{idle_gap_text()}")


def idle_gap_text():
    rows, med = [], {}
    for gap in (0, 200, 1000, 3000, 10000):
        d = A.load(f'chunk_v2_r11_gap{gap}')
        done = [r for r in d['rows'] if r['bytes'] == d['reply_len']]
        reply = np.array([r['pieces'][-1][0] for r in done])
        write = np.array([r['write_us'] for r in done])
        med[gap] = (np.median(write), np.median(reply))
        rows.append((f'{gap / 1e3:g}', f'{len(done):,}', f'{med[gap][0]:.0f}', f'{med[gap][1]:.0f}',
                     f'{np.percentile(reply, 99):.0f}'))
    tab = table(['Idle gap before the request (ms)', 'Reads', 'Write call, median (µs)',
                 'State read of one servo, median (µs)', 'State read of one servo, p99 (µs)'], rows,
                num=(0, 1, 2, 3, 4),
                caption='Table 2.2. Latency of a state read of servo 1 after an idle gap, return delay 0, servos '
                        'idle, with the sketch of pull request 5 on the board (chunk_probe.py). The write call '
                        'returns when the kernel reports the USB transfer of the request done.')
    return (
        f"<p>The latencies of Table 2.1 were measured back to back: each call started when the one before "
        f"returned. After an idle gap a read took longer (Table 2.2). A state read of one servo had a median of "
        f"{med[0][1]:.0f} µs with no gap, {med[200][1]:.0f} µs after 0.2 ms and "
        f"{min(med[g][1] for g in (1000, 3000, 10000)):.0f} to {max(med[g][1] for g in (1000, 3000, 10000)):.0f} µs "
        f"after 1, 3 or 10 ms. Part of the difference arose "
        f"before the request reached the board. The write call took {med[0][0]:.0f} µs back to back and "
        f"{min(med[g][0] for g in (200, 1000, 3000, 10000)):.0f} to {max(med[g][0] for g in (200, 1000, 3000, 10000)):.0f} µs after a gap. "
        f"A loop at 100 Hz leaves about 8 ms between cycles, so the first read of each cycle falls in the second "
        f"group.</p>{tab}")


def calls_section(c, loops):
    m250, m0, b250, b0 = c[('main', 250)], c[('main', 0)], c[('branch', 250)], c[('branch', 0)]
    rows = []
    spec = (('legacy_state_10_reads', 'm', 'Old state callback (10 reads)'),
            ('get_aperture', 'm', f'{code("get_aperture()")}'),
            ('read_state', 'b', f'{code("read_state()")} (new)'),
            ('set_goal_aperture_default_1mm', 'm', f'{code("set_goal_aperture")}, default, 1 mm'),
            ('set_goal_aperture_default_5mm', 'm', f'{code("set_goal_aperture")}, default, 5 mm'),
            ('set_goal_aperture_no_record_1mm', 'm', f'{code("record_load=False")} (the service), 1 mm'),
            ('set_goal_aperture_no_record_5mm', 'm', f'{code("record_load=False")} (the service), 5 mm'),
            ('set_goal_aperture_no_wait_1mm', 'm', f'{code("disable_wait=True")}, 1 mm'),
            ('set_goal_aperture_no_wait_5mm', 'm', f'{code("disable_wait=True")}, 5 mm'),
            ('command_aperture_1mm', 'b', f'{code("command_aperture()")} (new), 1 mm'),
            ('command_aperture_5mm', 'b', f'{code("command_aperture()")} (new), 5 mm'))
    for key, src, label in spec:
        a, z = (m250, m0) if src == 'm' else (b250, b0)
        rows.append((label, f"{a[key]['n']}", f"{a[key]['median']:.2f}", f"{z[key]['median']:.2f}"))
    tab = table(['Call', 'n', '500 µs median (ms)', '0 µs median (ms)'], rows, num=(1, 2, 3),
                caption='Table 3.1. Gripper calls on origin/main and, for the new functions, on the branch. '
                        'Reads were made back to back. Moves alternated between 60 mm and 61 or 65 mm, at moving '
                        'speed 100 and torque limit 200, and each started from rest.')
    lrows = []
    for r in loops:
        lrows.append((esc(r['what']), f"{2 * r['rdt']} µs", f"{r['rate']}", f"{r['duration_s']:.0f}",
                      f"{r['cycles']:,}", f"{r['missed']:,}", f"{r['errors']}", f"{r['achieved_hz']:.2f}",
                      f"{r['cycle']['median']:.2f}", f"{r['cycle']['p99']:.2f}", f"{r['cycle']['max']:.2f}",
                      f"{r['cpu']:.2f}"))
    ltab = table(['Loop body', 'Return delay', 'Target (Hz)', 'Run (s)', 'Cycles', 'Missed periods', 'Failures',
                  'Achieved (Hz)', 'Cycle median (ms)', 'Cycle p99 (ms)', 'Cycle max (ms)', 'CPU (cores)'],
                 lrows, num=tuple(range(2, 12)),
                 caption='Table 3.2. Fixed-rate loops. The last row also sends both goals (the positions held) '
                         'by SYNC_WRITE every cycle.')
    by = {r['name']: r for r in loops}
    leg250 = by.get('loop_main_legacy_rdt250_100hz')
    leg0 = by.get('loop_main_legacy_rdt0_100hz')
    new250 = by.get('loop_branch_read_rdt250_100hz')
    new0 = by.get('loop_branch_read_rdt0_100hz')
    new200 = by.get('loop_branch_read_rdt0_200hz')
    text = (
        f"<p>The {code('set_position')} service calls {code('set_goal_aperture(record_load=False)')}. It writes "
        f"both goals and then sleeps 11 ms for each tick between the old and the new goal. A 5 mm move took "
        f"{m250['set_goal_aperture_no_record_5mm']['median']:.0f} ms, and a 1 mm move "
        f"{m250['set_goal_aperture_no_record_1mm']['median']:.0f} ms (Table 3.1). The default "
        f"{code('record_load=True')} steps the goal one tick at a time and took "
        f"{m250['set_goal_aperture_default_5mm']['median']:.0f} ms for 5 mm. These waits do not depend on the "
        f"bus: at return delay 0 the service still took {m0['set_goal_aperture_no_record_5mm']['median']:.0f} ms. "
        f"{code('command_aperture')} sends the same goals in one SYNC_WRITE and returned in "
        f"{b250['command_aperture_5mm']['median']:.2f} ms. Over the same moves the branch's goals equal "
        f"{code('set_goal_aperture')}'s goals (tests in {code('tests/test_ax12_streaming.py')}).</p>")
    if leg250 and new250:
        text += (
            f"<p>In a 100 Hz loop the old 10-read state ran at {leg250['achieved_hz']:.1f} Hz, with "
            f"{leg250['missed']:,} of {leg250['scheduled']:,} periods missed (Table 3.2). The new "
            f"{code('read_state')} ran every period at both return delays, with "
            f"{new250['cpu']:.2f} cores at 500 µs")
        text += f" and {new0['cpu']:.2f} at 0 µs" if new0 else ''
        text += '.'
        if new200:
            text += (f" At 200 Hz and return delay 0 it missed {new200['missed']} of {new200['scheduled']:,} "
                     f"periods and used {new200['cpu']:.2f} cores.")
        if new0:
            text += (f" A cycle in a loop took about 0.5 ms longer than the same call made back to back: "
                     f"{new0['cycle']['median']:.2f} against {b0['read_state']['median']:.2f} ms at return delay 0.")
        if leg0:
            text += (f" At return delay 0 the old 10-read state reached {leg0['achieved_hz']:.1f} Hz at the 100 Hz "
                     f"target.")
        text += '</p>'
    hold = by.get('loop_branch_hold_rdt0_100hz_600s')
    if hold:
        text += (f"<p>The 10-minute run read both servos and wrote both goals every period at return delay 0: "
                 f"{hold['cycles']:,} cycles, {hold['missed']} missed periods and {hold['errors']} failed "
                 f"transactions. Its longest cycle took {hold['cycle']['max']:.2f} ms and the p99 was "
                 f"{hold['cycle']['p99']:.2f} ms.</p>")
    return text + tab + ltab


# ------------------------------------------------------------------ step response, tracking

STEP_TORQUES = (100, 200, 400, 1023)


def fig_step(records):
    panels = ((0, 2.0, 150.0, '(a) 2° steps, no speed limit'), (0, 30.0, 1000.0, '(b) 30° steps, no speed limit'),
              (100, 30.0, 1000.0, '(c) 30° steps, moving speed 100'))
    # Where each label sits, as a fraction of the step on its curve; panel (a) labels the three coinciding curves once.
    label_at = {2.0: {100: (0.55, '100'), 400: (0.9, '200, 400 and 1023')},
                30.0: {100: (0.3, '100'), 200: (0.45, '200'), 400: (0.6, '400'), 1023: (0.85, '1023')}}
    fig, axes = plt.subplots(1, 3, figsize=(10.5, 3.1))
    for ax, (speed, size, t_max, title) in zip(axes, panels):
        grid = np.arange(0.0, t_max, 0.5)
        ax.axvspan(0, 10, color='#f2f2f2', lw=0)
        ax.axhline(size, color=INK2, lw=0.8, ls='--')
        top = 1.12 * size
        for torque, color in zip(STEP_TORQUES, RAMP5[1:]):
            g, y, n = A.mean_trace(records, speed, torque, size, grid_ms=grid, reduce=np.median)
            ax.plot(g, y, color=color, label=f'{torque}')
            top = max(top, 1.04 * float(np.max(y)))
            if speed == 0 and torque in label_at[size]:
                frac, text = label_at[size][torque]
                i = min(len(g) - 1, int(np.searchsorted(y, frac * size)))
                left = size == 2.0 and torque == 400          # the bundle of three: label on its empty left side
                label_end(ax, g[i], y[i], text, dx=-5 if left else 5, ha='right' if left else 'left')
        ax.set_xlim(0, t_max)
        ax.set_ylim(-0.05 * size, top)
        ax.set_title(title, loc='left')
        ax.set_xlabel('Time after the goal write (ms)')
    axes[0].set_ylabel('Crank angle moved toward the goal (°)')
    axes[2].legend(title='Torque limit', loc='lower right')
    fig.tight_layout()
    return png(fig)


def fig_bode(trk, ros_stream):
    series = [('A', 'A: speed 100, torque 200', CAT[0], '-', 'o'), ('B', 'B: no speed limit, torque 1023', CAT[1], '-', 's'),
              ('C', 'C: no speed limit, torque 200', CAT[2], '-', '^')]
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6.4, 5.2), sharex=True)
    for key, label, color, ls, marker in series:
        if key not in trk:
            continue
        f = np.array([s['f'] for s in trk[key]['sines']])
        g = np.array([s['gain'] for s in trk[key]['sines']])
        ph = np.degrees(np.unwrap(np.radians([s['phase_deg'] for s in trk[key]['sines']])))
        ax1.plot(f, g, color=color, ls=ls, marker=marker, ms=5, label=label)
        ax2.plot(f, ph, color=color, ls=ls, marker=marker, ms=5, label=label)
    if ros_stream:
        f = np.array([s['f'] for s in ros_stream])
        ax1.plot(f, [s['gain'] for s in ros_stream], color=CAT[3], ls='--', marker='D', ms=5,
                 label='ROS node, speed 100, torque 200')
        ax2.plot(f, np.degrees(np.unwrap(np.radians([s['phase_deg'] for s in ros_stream]))), color=CAT[3], ls='--',
                 marker='D', ms=5, label='ROS node, speed 100, torque 200')
    ax1.axhline(1.0, color=INK2, lw=0.8)
    ax1.axhline(1 / math.sqrt(2), color=INK2, lw=0.8, ls=':')
    ax1.annotate('Gain 0.71 (−3 dB)', (0.5, 1 / math.sqrt(2)), xytext=(2, 3), textcoords='offset points',
                 va='bottom', fontsize=9, color=INK2)
    ax2.axhline(-90, color=INK2, lw=0.8, ls=':')
    ax1.set_xscale('log')
    ax1.set_xticks([0.5, 1, 2, 4, 6, 8])
    ax1.set_xticklabels(['0.5', '1', '2', '4', '6', '8'])
    ax1.set_ylabel('Gain G')
    ax2.set_ylabel('Phase φ (°)')
    ax2.set_xlabel('Frequency of the aperture sine (Hz)')
    ax1.legend(loc='lower left')
    fig.tight_layout()
    return png(fig)


def step_section(records, tab, upd):
    rows = []
    for speed in (0, 100):
        for torque in STEP_TORQUES:
            s2, s10, s30 = tab[(speed, torque, 2.0)], tab[(speed, torque, 10.0)], tab[(speed, torque, 30.0)]
            rows.append(('none' if speed == 0 else '100', torque, f"{s30['dead_ms']:.0f}",
                         f"{s30['d10']:.2f}", f"{s30['d20']:.2f}", f"{s30['d50']:.1f}",
                         f"{s30['slew_deg_s']:.0f}", f"{s30['slew_deg_s'] * 0.01:.2f}",
                         f"{s2['t90_ms']:.0f}", f"{s10['t90_ms']:.0f}", f"{s30['t90_ms']:.0f}",
                         f"{max(s2['final_err_ticks'], s10['final_err_ticks'], s30['final_err_ticks']):.1f}"))
    tab_html = table(['Speed limit', 'Torque limit', 'Dead time (ms)', 'd(10 ms) (°)', 'd(20 ms) (°)', 'd(50 ms) (°)',
                      'Slew speed (°/s)', 'Slew per 10 ms (°)', r'\(t_{90}\), 2° (ms)', r'\(t_{90}\), 10° (ms)',
                      r'\(t_{90}\), 30° (ms)',
                      'Final error (ticks)'],
                     rows, num=tuple(range(1, 12)),
                     caption='Table 4.1. Step responses from rest, medians over both fingers, both directions and 3 '
                             'repetitions (n = 12 per cell). Dead time and d(t) are for the 30° steps; the slew '
                             'speed is the mean speed between 20 % and 80 % of the 30° step. The final error is the '
                             'largest of the three step sizes\' medians.')
    s0 = {t: tab[(0, t, 30.0)] for t in STEP_TORQUES}
    sp = {t: tab[(100, t, 30.0)] for t in STEP_TORQUES}
    n_samples = sum(len(t['rows']) for t in A.load('step_rdt0')['results']['trials'])
    r50 = [r for r in records if r['torque'] == 50 and r['speed'] == 0]
    n50 = len({(r['size'], r['direction'], r['rep']) for r in r50})
    mv50 = max(float(np.max(np.abs(r['theta'] - r['theta'][0]))) for r in r50)
    ld50 = (min(r['max_load'] for r in r50), max(r['max_load'] for r in r50))
    t50_100 = [tab[(100, 50, s)] for s in (2.0, 10.0, 30.0)]
    fig = figure(fig_step(records), 'Step responses of the crank angle at four torque limits',
                 'Figure 4.1. Median crank angle moved toward the goal after a goal step, over n = 12 traces per '
                 'line. '
                 'The grey band is the first 10 ms, one period of a 100 Hz loop; the dashed line is the step size. '
                 'Labels are torque limits.')
    return (
        f"<p>The torque limit set the speed of the fingers. Without a speed limit the crank slewed at "
        f"{s0[100]['slew_deg_s']:.0f}, {s0[200]['slew_deg_s']:.0f}, {s0[400]['slew_deg_s']:.0f} and "
        f"{s0[1023]['slew_deg_s']:.0f} °/s at torque limits 100, 200, 400 and 1023 (Table 4.1, Figure 4.1b). "
        f"That is about 0.3 °/s per unit of torque limit. With moving speed 100, the node's default until commit "
        f"ae739ff, the slew "
        f"speed was {min(sp[t]['slew_deg_s'] for t in STEP_TORQUES[1:]):.0f} to "
        f"{max(sp[t]['slew_deg_s'] for t in STEP_TORQUES[1:]):.0f} °/s at torque limits 200 to 1023 and "
        f"{sp[100]['slew_deg_s']:.0f} °/s at 100 (Figure 4.1c). At speed 100 and torque limit 200, the node's "
        f"defaults before commit 7eb04f3, a moving crank turned {sp[200]['slew_deg_s'] * 0.01:.2f}° in a 10 ms period. At torque limit 1023 "
        f"without a speed limit it turned {s0[1023]['slew_deg_s'] * 0.01:.1f}°.</p>"
        f"<p>From rest the fingers started late. The moving flag was set in the first sample of all "
        f"{len(records) // 2} trials, a median of 0.8 ms after the write. The position first changed by 2 ticks "
        f"only after {s0[1023]['dead_ms']:.0f} ms at torque limit 1023 "
        f"and after {s0[100]['dead_ms']:.0f} ms at 100. With the speed limit the dead time was "
        f"{min(sp[t]['dead_ms'] for t in STEP_TORQUES):.0f} to {max(sp[t]['dead_ms'] for t in STEP_TORQUES):.0f} ms. "
        f"In the first 10 ms the median displacement was at most "
        f"{max(tab[k]['d10'] for k in tab if k[1] >= 100):.2f}° in any setting. A 2° step reached 90 % in {tab[(0, 200, 2.0)]['t90_ms']:.0f} ms at every torque limit from 200 "
        f"up. By the AX-12A manual the drive falls in proportion to the error within the compliance slope, 32 "
        f"ticks (9.4°) on both servos, so a 2° step stays inside it. The final error was 0.5 to 1.5 ticks.</p>"
        f"<p>At torque limit 50 and no speed limit the fingers stayed at the open stop where the sweep began. In "
        f"each of the {n50} trials a finger moved at most {mv50:.1f}° ({mv50 / A.TICK_DEG:.0f} ticks) in 2 s. The "
        f"peak loads read from the servos were {ld50[0]:.0f} to {ld50[1]:.0f}. With the speed limit, starting from "
        f"mid-range, the fingers fell short of 90 % of the step in {sum(t['unreached'] for t in t50_100)} of "
        f"{sum(t['n'] for t in t50_100)} finger moves.</p>"
        f"<p>The present load and present speed registers changed every {upd['load']['median']:.0f} ms while a "
        f"servo moved (10th to 90th percentile {upd['load']['p10']:.0f} to {upd['load']['p90']:.0f} ms, "
        f"n = {upd['load']['n']}). The present position changed at a median interval of "
        f"{upd['position']['median']:.1f} ms and at {upd['position']['p10']:.1f} ms at the 10th percentile, near "
        f"the sampling interval. One of the {n_samples:,} samples of the sweep read a position of 256 between "
        f"511 and 512, the high byte of 511 with the low byte of 512; the median traces of Figure 4.1 leave it "
        f"out. The load reading, the only force signal of the driver, is therefore "
        f"a sample about {1e3 / upd['load']['median']:.1f} times a second.</p>{tab_html}{fig}")


def track_section(trk, diag, ros_stream, limits):
    freqs = [s['f'] for s in trk['A']['sines']]
    rows = []
    for key, label in (('A', 'A: speed 100, torque 200'), ('B', 'B: no speed limit, torque 1023'),
                       ('C', 'C: no speed limit, torque 200')):
        rows.append([label] + [f"{s['gain']:.2f}" for s in trk[key]['sines']])
        rows.append(['  phase (°)'] + [f"{p:.0f}" for p in
                                      np.degrees(np.unwrap(np.radians([s['phase_deg'] for s in trk[key]['sines']])))])
    tab = table(['Setting, gain G and phase φ'] + [f'{f:g} Hz' for f in freqs], rows, num=tuple(range(1, 7)),
                caption='Table 5.1. Sine tracking at 100 Hz, centre 60 mm, amplitude 5 mm, both fingers. '
                        'Each sine ran for at least 3 periods and 4 s; the first period is excluded from the fit.')
    a, b, c = trk['A'], trk['B'], trk['C']
    dd = trk.get('D')
    t1023, t400 = diag
    fig = figure(fig_bode(trk, ros_stream), 'Gain and phase of the aperture against sine frequency',
                 'Figure 5.1. Gain and phase of the measured aperture against the commanded aperture, amplitude 5 mm. '
                 'The ROS node series was streamed through gripper/command_aperture (Section 7).')

    def g(tr, f):
        return next(s for s in tr['sines'] if s['f'] == f)

    v1023 = t1023['vmin']
    text = (
        f"<p>Each setting followed a 5 mm sine with a gain between {min(g(t, f)['gain'] for t in (a, b, c) for f in (0.5, 1.0, 2.0)):.2f} "
        f"and {max(g(t, f)['gain'] for t in (a, b, c) for f in (0.5, 1.0, 2.0)):.2f} up to 2 Hz (Table 5.1, Figure 5.1). "
        f"At 0.5 Hz the delay was {g(b, 0.5)['delay_ms']:.0f} to {g(a, 0.5)['delay_ms']:.0f} ms. "
        f"At torque limit 200 the gain fell to {g(a, 4.0)['gain']:.2f} at 4 Hz and {g(a, 6.0)['gain']:.2f} at "
        f"6 Hz, with or without the speed limit. At torque limit 1023 the gain rose to {g(b, 4.0)['gain']:.2f} at "
        f"4 Hz and was {g(b, 8.0)['gain']:.2f} at 8 Hz. Interpolated on a log frequency scale, the gain fell "
        f"through 0.71 at {crossing(a['sines']):.1f} Hz in setting A, {crossing(c['sines']):.1f} Hz in C and "
        f"{crossing(b['sines']):.1f} Hz in B. The three runs had {a['n']:,} cycles each, with "
        f"{sum(t['missed'] for t in (a, b, c))} missed periods and {sum(t['errors'] for t in (a, b, c))} failed "
        f"transactions. The read took {a['read_ms']:.2f} ms (median) and the SYNC_WRITE {a['write_ms']:.2f} ms.</p>")
    if dd:
        text += (
            f"<p>With a 20 mm amplitude at torque limit 1023 (centre 50 mm), the fit gave gains of "
            f"{g(dd, 0.5)['gain']:.2f}, {g(dd, 1.0)['gain']:.2f} and {g(dd, 2.0)['gain']:.2f} at 0.5, 1 and 2 Hz. At "
            f"4 Hz {dd['errors']} reads failed and {dd['missed']} periods were missed. A second run of that 4 Hz "
            f"segment, with the supply voltage logged, failed in the same way: {t1023['errors']} reads of servo "
            f"{'/'.join(map(str, t1023['err_ids']))} got no status packet. The supply voltage reported by the "
            f"servos fell from a median of {t1023['vmed'][0]:.1f} V to {v1023[0]:.1f} V at servo 1 and "
            f"{v1023[1]:.1f} V at servo 2. Servo 1's LED register, set to 1 before the run, read 0 after it; the "
            f"register is in RAM and reads 0 after a restart. {t1023['bad_l']} reads of servo 1 and "
            f"{t1023['bad_r']} of servo 2 returned a present load above 2047, outside the range of the 11-bit "
            f"register. At torque limit 400 the same motion kept both voltages at or above {t400['vmin'].min():.1f} V, "
            f"and no read failed.</p>")
    tab2 = ''
    if limits:
        by = {x['torque']: x for x in limits if x['started'] >= '16:00'}
        rows = [[x['started'], str(x['torque']), f"{x['vmin'][0]:.1f}", f"{x['vmin'][1]:.1f}", f"{x['gain']:.2f}",
                 str(x['errors']), str(x['missed']), 'servo 1' if x['led_end'] and x['led_end'][0] == 0 else 'none']
                for x in limits]
        tab2 = table(['Run', 'Torque limit', 'Lowest voltage, servo 1 (V)', 'Lowest voltage, servo 2 (V)',
                      'Gain G at 4 Hz', 'Failed reads', 'Missed periods', 'Restart'], rows, num=(1, 2, 3, 4, 5, 6),
                     caption='Table 5.2. A 4 Hz sine of 20 mm amplitude around 50 mm without a speed limit, 6 s per '
                             'run, on 2026-12-03. Lowest voltage: the smallest value of the servo\'s present voltage '
                             '(register 42, steps of 0.1 V) in the run. Restart: a servo whose LED register, set to 1 '
                             'before the run, read 0 after it. The gain at 1023 is fitted to the '
                             f"{next(x for x in limits if x['torque'] == 1023)['n']} samples that were read.")
        text += (
            f"<p>At 16:18 the same 4 Hz segment ran again at torque limits 400, 600 and 800 (Table 5.2). No read "
            f"failed, no period was missed and no servo restarted. At 600 both voltages stayed at or above "
            f"{by[600]['vmin'].min():.1f} V. At 800 they fell to {by[800]['vmin'][0]:.1f} V at servo 1 and "
            f"{by[800]['vmin'][1]:.1f} V at servo 2, close to the {v1023.min():.1f} V of the run at 1023. The gain "
            f"at 4 Hz rose with the limit, from {by[400]['gain']:.2f} at 400 to {by[600]['gain']:.2f} at 600 and "
            f"{by[800]['gain']:.2f} at 800.</p>")
    return text + tab + fig + tab2


def crossing(sines, level=1 / math.sqrt(2)):
    """Frequency (Hz) where the gain last falls through `level`, log-linear between the bracketing points."""
    pts = [(s['f'], s['gain']) for s in sines]
    for (f0, g0), (f1, g1) in zip(pts, pts[1:]):
        if g0 >= level > g1:
            w = (g0 - level) / (g0 - g1)
            return math.exp(math.log(f0) + w * (math.log(f1) - math.log(f0)))
    return math.nan


def force_section(tab, sq, torque_test):
    s0 = {t: tab[(0, t, 30.0)] for t in STEP_TORQUES}
    sp = [tab[(100, t, 30.0)]['slew_deg_s'] for t in STEP_TORQUES if t >= 200]
    lo, hi = min(sp + [s0[200]['slew_deg_s']]), max(sp + [s0[200]['slew_deg_s']])
    end = and_join(f"{tr['end_pos'][0]} and {tr['end_pos'][1]} (loads {tr['end_load'][0]} and "
                   f"{tr['end_load'][1]}) at torque limit {tr['torque']}" for tr in sq['trials'])
    return (
        f"<p>The torque limit caps the drive of the motor, so it limits speed as well as force. Without a speed "
        f"limit the fingers slewed at {s0[200]['slew_deg_s']:.0f} °/s at torque limit 200 and at "
        f"{s0[1023]['slew_deg_s']:.0f} °/s at 1023 (Section 4). Under either of the node's earlier default "
        f"limits alone, moving speed 100 or torque limit 200, the crank turned at {lo:.0f} to {hi:.0f} °/s. That is "
        f"under a quarter of the speed at torque limit 1023.</p>"
        f"<p>Register 18 (alarm shutdown) is 36 on both servos, so an overload alarm turns the torque off and the "
        f"fingers go limp. By the AX-12A manual the alarm also sets the torque limit to 0. After a torque-off on "
        f"the bench, a write of the moving speed, of the torque limit or of a goal position each turned the torque "
        f"back on ({torque_test}). GOLEM's grip-hold loop makes such writes every 200 ms while an object is held "
        f"({code('GRIP_HOLD_RATE_HZ = 5.0')} in {code('golem_skills/base.py')}). It calls "
        f"{code('reset_overload')} and then {code('close')}. On origin/main {code('reset_overload')} writes the "
        f"torque limit 200 ({code('Gripper.default_parameters')}), the moving speed 100 and the compliance "
        f"settings.</p>"
        f"<p>On origin/main the force limit that GOLEM requests is replaced by that write. {code('set_force')} "
        f"maps newtons to the torque limit by a factor of 10, so GOLEM's {code('GRIP_FORCE_N = 15.0')} sets 150. "
        f"Within 200 ms of the close the hold loop has written 200. During a hold the servos therefore push with "
        f"up to 20 % of their maximum torque, whatever value {code('set_force')} wrote. {code('close')} commands "
        f"each finger 4° short of its closed stop. In this branch {code('set_force')} uses "
        f"{code('Gripper.set_force')} and {code('reset_overload')} restores its limit, so GOLEM's 15 N gives 341 "
        f"through a hold (measured on the H1-2 in Section 9).</p>"
        f"<p>Without an object between the pads, the {code('squeeze')} command of {code('ax12_bench.py')} closed "
        f"both fingers toward the closed stops of the calibration (goals {sq['closed_goals'][0]} and "
        f"{sq['closed_goals'][1]}). They ended at {end}, without an overload alarm. A stall on a rigid block is "
        f"item 2 of Section 10, and holds of a soft object on the H1-2 are in Section 9. The load register, which "
        f"a grip check reads, refreshes every 131 ms (Section 4).</p>")


def ros_section(rm, r10, r100, subs, cpu, trk):
    ga = {s['f']: s for s in trk['A']['sines']}
    s100, s10 = r100['stream'], r10['stream']
    dgain = max(abs(s['gain'] - ga[s['f']]['gain']) for s in s100)
    dphase = max(abs(s['phase_deg'] - ga[s['f']]['phase_deg']) for s in s100)

    def span(r):
        rt = sorted(c['round_trip_us'] / 1e3 for c in r['service']['calls'][1:])
        return f"{rt[0]:.0f} to {rt[-1]:.0f}"

    dash = '–'
    rows = [
        ('State rate received (Hz)', f"{rm['idle']['rate_hz']:.2f}", f"{r10['idle']['rate_hz']:.2f}",
         f"{r100['idle']['rate_hz']:.2f}"),
        ('Longest gap between state messages (ms)', f"{rm['idle']['gap_max_ms']:.0f}",
         f"{r10['idle']['gap_max_ms']:.0f}", f"{r100['idle']['gap_max_ms']:.1f}"),
        ('set_position round trip, 5 mm, median (ms)', f"{rm['service']['median_ms']:.0f}", dash,
         f"{r100['service']['median_ms']:.0f}"),
        ('set_position round trip, 5 mm, range (ms)', span(rm), dash, span(r100)),
        ('Node CPU, 30 s idle (cores)', f"{cpu['origin_main']:.3f}", dash, f"{cpu['branch']:.3f}"),
    ]
    tab = table(['Measurement', 'origin/main', 'Branch, state at 10 Hz', 'Branch, state at 100 Hz'],
                rows, num=(1, 2, 3),
                caption='Table 7.1. gripper_node on wxie-pc at return delay 0, with the gripper\'s calibration, '
                        'and a single-threaded subscriber. The service ranges exclude the first call, which moved '
                        'from the open position. The CPU of the branch was measured on an earlier version of its '
                        'node, which published state at 100 Hz by default and sent streamed goals at the next '
                        'state tick. A dash marks a measurement that was not made.')
    text = (
        f"<p>The nodes were started with the calibration of the wxie-pc gripper and checked with "
        f"{code('ros_check.py')} (ROS 2 Humble, domain 87, localhost only), which spins a single-threaded "
        f"executor. origin/main published {code('gripper/state')} at {rm['idle']['rate_hz']:.2f} Hz. The branch "
        f"published {r10['idle']['rate_hz']:.2f} Hz with {code('state_rate_hz')} at 10 Hz, its default until "
        f"commit ae739ff, and "
        f"{r100['idle']['rate_hz']:.2f} Hz with {code('state_rate_hz:=100')}: {r100['idle']['n']:,} messages in "
        f"30 s, none more than {r100['idle']['gap_max_ms']:.0f} ms after the one before (Table 7.1). The "
        f"{code('set_position')} service took a median of {rm['service']['median_ms']:.0f} ms on origin/main and "
        f"{r100['service']['median_ms']:.0f} ms on the branch for a 5 mm move. Over 30 s idle the branch's node "
        f"used {cpu['branch']:.3f} cores with the state at 100 Hz, and origin/main's node {cpu['origin_main']:.3f} "
        f"cores at 10 Hz.</p>"
        f"<p>A sine streamed on {code('gripper/command_aperture')} at 100 Hz was followed with gains of "
        + and_join(f"{s['gain']:.2f}" for s in s100) + " at " + and_join(f"{s['f']:g}" for s in s100)
        + f" Hz, fitted to the 100 Hz state (Figure 5.1). The gains differ from those of bench setting A, speed "
        f"100 and torque limit 200, by at most {dgain:.3f}, and the phases by at most {dphase:.1f}°. "
        f"With the state at 10 Hz the gains were " + and_join(f"{s['gain']:.2f}" for s in s10)
        + f", fitted to {min(s['n_state'] for s in s10)} to {max(s['n_state'] for s in s10)} state messages per "
        f"frequency.</p>")
    if subs:
        two, eight, one = subs[2], subs[8], subs[1]
        text += (
            f"<p>Python subscribers that spin a {code('MultiThreadedExecutor')} fell behind the 100 Hz topic. "
            f"With 2 threads three runs received " + and_join(f"{r['rate_hz']:.1f}" for r in two)
            + f" Hz, with pauses of up to {max(r['gap_max_ms'] for r in two) / 1e3:.2f} s. With 8 threads one run "
            f"received {eight[0]['rate_hz']:.1f} Hz, with pauses of up to {eight[0]['gap_max_ms'] / 1e3:.2f} s. "
            f"Single-threaded subscribers received " + and_join(sorted({f"{r['rate_hz']:.2f}" for r in one}))
            + f" Hz in each of two runs, with no gap longer than {max(r['gap_max_ms'] for r in one):.1f} ms. During the "
            f"ROS checks another process kept one of the 16 cores of wxie-pc busy. GOLEM's skills node spins an "
            f"8-thread {code('MultiThreadedExecutor')} and subscribes to the state of both grippers. Commit ae739ff "
            f"sets the default state rate to 50 Hz. On the H1-2 a client that spins a "
            f"{code('MultiThreadedExecutor')} received that rate in full between service calls (Section 9).</p>")
    return text + tab + golem_sequence_text()


def golem_sequence_text():
    d = A.load('golem_sequence_p12')
    calls, summ = d['calls'], d['summary']
    rows = []
    for name in ('set_position', 'set_force', 'close', 'reset_overload'):
        ms_ = sorted(c['seconds'] * 1e3 for c in calls if c['name'] == name)
        rows.append((code(name), f'{len(ms_)}', f'{ms_[len(ms_) // 2]:.1f}', f'{ms_[-1]:.1f}',
                     f"{sum(not c['success'] for c in calls if c['name'] == name)}"))
    tab = table(['Service', 'Calls', 'Median (ms)', 'Longest (ms)', 'Failed'], rows, num=(1, 2, 3, 4),
                caption='Table 7.2. GOLEM\'s sequence of service calls against gripper_node on wxie-pc at 17:56 '
                        '(golem_sequence.py, runs/phase12.sh), without an object between the pads. Durations from '
                        'the call to the response in the client.')
    sp = {c['position']: c for c in calls if c['name'] == 'set_position'}
    first_close = next(i for i, c in enumerate(calls) if c['name'] == 'close')
    hold = [c for c in calls[first_close + 1:] if c['name'] in ('reset_overload', 'close')]   # the grip-hold ticks
    return (
        f"<p>{code('golem_sequence.py')} called the services of a running node in the order and with the "
        f"timeouts of {code('golem_skills/base.py')}: {code('set_position')} 106 mm at speed 1.0, "
        f"{code('set_force')} 15 N and {code('close')}, a wait of 1 s, then 25 grip-hold ticks at 5 Hz of "
        f"{code('reset_overload')} and {code('close')} with a timeout of 0.15 s each, and finally "
        f"{code('set_position')} 50 mm and 106 mm. The node ran from commit 9d9b373 of pull request 5, which "
        f"contains this branch up to 2b73a44. All {len(calls)} calls succeeded (Table 7.2). The longest of the "
        f"{len(hold)} calls of the grip-hold ticks took {max(c['seconds'] for c in hold) * 1e3:.1f} ms. "
        f"{code('set_position')} to 50 mm returned "
        f"after {sp[50.0]['seconds'] * 1e3:.0f} ms at {sp[50.0]['actual_position']:.2f} mm. There was no object "
        f"between the pads, and no overload occurred. The recovery from an overload ran on the simulated bus "
        f"({code('tests/test_gripper_node.py')}), and on the H1-2 with an object (Section 9).</p>{tab}"
        f"<p>The client aborted at exit, after it had written its results, because its executor thread was still "
        f"running ({code('terminate called without an active exception')} in {code('runs/phase12_golem.log')}). "
        f"{code('golem_sequence.py')} now joins that thread before it shuts down. Against the node on the "
        f"simulated bus it then exited with status 0.</p>")


# ------------------------------------------------------------------ the two grippers of the H1-2 (2026-12-08)

H12 = HERE / 'data' / 'phase13_h12'
SIDES = ('left', 'right')
GOLEM_PR = 'https://github.com/correlllab/GOLEM/pull/97'
SEQ_RUNS = ('main_factory', 'pr5_factory', 'main_v2', 'pr5_v2', 'main_v2_rd0', 'pr5_v2_rd0', 'ccd7d26_v2_rd0')
# Hold runs in the order they were made: file, driver, torque limit during the hold, length of the hold in s.
HOLDS = (('hold_left_main_v2_rd0_15N', 'origin/main', 200, 5),
         ('hold_left_ccd7d26_v2_rd0_15N', 'ccd7d26', 341, 5),
         ('hold_left_ccd7d26_v2_rd0_25.7N', 'ccd7d26', 601, 5),
         ('hold_left_ccd7d26_v2_rd0_60s_25.7N', 'ccd7d26', 601, 60),
         ('hold_left_ccd7d26_v2_rd0_60s_15N', 'ccd7d26', 341, 60))
BAND_N = 0.15       # half-width of the band around the median force estimate of a hold


def h12(name):
    with open(H12 / f'{name}.json') as fh:
        d = json.load(fh)
    return d['results'] if name.startswith(('bus_', 'calls_')) else d


def lr(f, fmt='{:.2f}'):
    """'left / right': a function of the side, formatted for each gripper."""
    return ' / '.join(fmt.format(f(s)) for s in SIDES)


def hold_window(d):
    """The state messages of the grip-hold ticks, from the first reset_overload call to the set_position call
    (50 mm) that ends them, and the window's start and end. golem_sequence.py times the states from the start of
    its first call, as hold_summary.py does."""
    t0 = d['calls'][0]['t']
    r0 = next(c for c in d['calls'] if c['name'] == 'reset_overload')['t'] - t0
    end = [c for c in d['calls'] if c['name'] == 'set_position'][1]['t'] - t0
    return [x for x in d['states'] if r0 <= x[0] < end], r0, end


def tick_rate(d):
    """State rate during the grip-hold ticks: the messages less one over the time from the first to the last."""
    states = hold_window(d)[0]
    return (len(states) - 1) / (states[-1][0] - states[0][0])


def overload_lines(name):
    """Overload errors in a launch log. Only the left node (gripper_node-1), which closed on the object, printed
    any."""
    lines = [ln for ln in (H12 / f'launch_{name}.log').read_text().splitlines() if 'Overload error' in ln]
    assert all(ln.startswith('[gripper_node-1]') for ln in lines), name
    return len(lines)


def sp_ms(d, i):
    return [c for c in d['calls'] if c['name'] == 'set_position'][i]['seconds'] * 1e3


def opens_mm(d):
    return [c['actual_position'] for c in d['calls'] if c['name'] == 'set_position' and c['position'] == 106.0]


def call_median(d, name):
    return d['summary']['calls'][name]['median_ms']


def dip(name, median):
    """The interval of a hold in which the force estimate left the band around its median: first and last time
    (s from the first grip-hold tick), lowest estimate, aperture range, and the inward travel of the right finger
    and the outward travel of the left finger from their medians over the second before the interval."""
    states, r0, _ = hold_window(h12(name))
    t = np.array([x[0] for x in states]) - r0
    force = np.array([x[2] for x in states])
    out = np.flatnonzero(np.abs(force - median) > BAND_N)
    t1, t2 = t[out[0]], t[out[-1]]
    inside = (t >= t1 - 0.2) & (t <= t2 + 0.2)
    before = (t >= t1 - 1.2) & (t < t1 - 0.2)
    right = np.array([x[4][0] for x in states])        # gripper/state finger_positions is [right, left]
    left = np.array([x[4][1] for x in states])
    ap = np.array([x[1] for x in states])
    return {'t1': t1, 't2': t2, 'n': len(out), 'low': force[inside].min(), 'ap': (ap[inside].min(), ap[inside].max()),
            'ap_before': float(np.median(ap[before])),
            'right_in': float(np.median(right[before]) - right[inside].min()),
            'left_out': float(left[inside].max() - np.median(left[before]))}


def h12_numbers():
    seq = {(v, s): h12(f'golem_{s}_{v}') for v in SEQ_RUNS for s in SIDES}
    for d in seq.values():
        assert len(d['calls']) == 55 and all(c['success'] for c in d['calls'])
    holds = {}
    for name, driver, limit, secs in HOLDS:
        d = h12(name)
        assert all(c['success'] for c in d['calls'])
        states = hold_window(d)[0]
        holds[name] = dict(HS.summarize(str(H12 / f'{name}.json')), driver=driver, limit=limit, seconds=secs,
                           calls=len(d['calls']), overloads=overload_lines(name),
                           temp=(states[0][3], max(x[3] for x in states)))
    return seq, holds


def fig_holds():
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6.4, 4.6), sharex=True)
    for name, label, color in (('hold_left_ccd7d26_v2_rd0_60s_15N', '15 N', CAT[0]),
                               ('hold_left_ccd7d26_v2_rd0_60s_25.7N', '25.7 N', CAT[1])):
        states, r0, _ = hold_window(h12(name))
        t = np.array([x[0] for x in states]) - r0
        force = np.array([x[2] for x in states])
        ap = np.array([x[1] for x in states])
        ax1.plot(t, force, color=color, lw=1.0, label=label)
        ax2.plot(t, ap, color=color, lw=1.0, label=label)
        label_end(ax1, t[-1], force[-1], label)
        label_end(ax2, t[-1], ap[-1], label)
    ax1.set_xlim(0, 60)
    ax1.set_ylim(0, 15)
    ax1.set_ylabel('Force estimate (N per finger)')
    ax2.set_ylabel('Aperture (mm)')
    ax2.set_xlabel('Time since the first grip-hold tick (s)')
    ax1.legend(title='Force request', loc='lower left', ncol=2)
    fig.tight_layout()
    return png(fig)


def h12_section(seq, holds):
    tags = ('factory', 'v2', 'v2_rd0')
    bus = {(s, tag): h12(f'bus_{s}_{tag}') for s in SIDES for tag in tags}
    calls = {(s, tag): h12(f'calls_{s}_{tag}') for s in SIDES for tag in tags}
    n_bus = {v['summary']['n'] for r in bus.values() for v in r.values()}
    n_calls = {r[k]['summary']['n'] for r in calls.values() for k in ('legacy_state_10_reads', 'read_state')}
    assert len(n_bus) == 1 and len(n_calls) == 1
    assert all(v['failures'] == 0 for r in list(bus.values()) + list(calls.values()) for v in r.values())

    def med(d, key):
        return d[key]['summary']['median_us'] / 1e3

    rows = []
    for src, key, label in ((bus, 'read2_position', 'Read of 2 bytes (present position)'),
                            (bus, 'read11_state', 'State read of one servo (11 bytes)'),
                            (bus, 'state_two_servos', 'Two-servo state read'),
                            (calls, 'legacy_state_10_reads', 'Old state callback (10 reads)'),
                            (calls, 'read_state', code('read_state()'))):
        rows.append([label] + [lr(lambda s, src=src, key=key, tag=tag: med(src[(s, tag)], key)) for tag in tags])
    tab1 = table(['Transaction', 'Sketch as found, return delay 500 µs (ms)',
                  'Sketch of pull request 5, return delay 500 µs (ms)', 'Sketch of pull request 5, return delay 0 (ms)'],
                 rows, num=(1, 2, 3),
                 caption=f'Table 9.1. Median latency of transactions made back to back on pc4 with the servos idle '
                         f'(ax12_bench.py bus and calls), left / right gripper. n = {n_bus.pop():,} per row of the '
                         f'first three and {n_calls.pop()} per row of the last two; no transaction failed.')
    shift = max(abs(src[(s, 'v2')][k]['summary']['median_us'] - src[(s, 'factory')][k]['summary']['median_us'])
                for s in SIDES for src, k in ((bus, 'state_two_servos'), (calls, 'legacy_state_10_reads')))

    cols = (('main_factory', 'origin/main, sketch as found, 500 µs'),
            ('pr5_factory', '0398b32, sketch as found, 500 µs'),
            ('main_v2_rd0', 'origin/main, sketch of pull request 5, 0 µs'),
            ('ccd7d26_v2_rd0', 'ccd7d26, sketch of pull request 5, 0 µs'))

    def row(label, f, fmt):
        return [label] + [lr(lambda s, v=v: f(seq[(v, s)]), fmt) for v, _ in cols]

    srows = [
        row(f'{code("set_position")} 106 mm, first call (ms)', lambda d: sp_ms(d, 0), '{:.0f}'),
        row(f'{code("set_position")} 50 mm (ms)', lambda d: sp_ms(d, 1), '{:.0f}'),
        row(f'{code("set_position")} 106 mm, last call (ms)', lambda d: sp_ms(d, 2), '{:.0f}'),
        row(f'{code("close")}, median (ms)', lambda d: call_median(d, 'close'), '{:.1f}'),
        row(f'{code("reset_overload")}, median (ms)', lambda d: call_median(d, 'reset_overload'), '{:.1f}'),
        row('State rate, whole sequence (Hz)', lambda d: d['summary']['state_rate_hz'], '{:.1f}'),
        row('State rate, grip-hold ticks (Hz)', tick_rate, '{:.1f}'),
        row('Aperture after the last open to 106 mm (mm)', lambda d: opens_mm(d)[-1], '{:.1f}'),
    ]
    tab2 = table(['Measurement, left / right gripper'] + [h for _, h in cols], srows, num=(1, 2, 3, 4),
                 caption='Table 9.2. GOLEM\'s sequence of service calls (golem_sequence.py) on each gripper of the '
                         'H1-2 without an object. A column gives the driver, the sketch on the boards and the return '
                         'delay. Each run made 55 calls on each gripper, and none failed.')
    pr_runs = [v for v in SEQ_RUNS if not v.startswith('main')]
    main_runs = [v for v in SEQ_RUNS if v.startswith('main')]
    moves = {k: [sp_ms(seq[(v, s)], i) for v in runs for s in SIDES for i in (1, 2)]
             for k, runs in (('pr', pr_runs), ('main', main_runs))}
    right_opens = {k: [a for v in runs for a in opens_mm(seq[(v, 'right')])]
                   for k, runs in (('pr', pr_runs), ('main', main_runs))}
    first_right = [sp_ms(seq[(v, 'right')], 0) for v in ('pr5_factory', 'pr5_v2', 'pr5_v2_rd0')]

    hrows = []
    for h in holds.values():
        f = h['hold_force_n']
        hrows.append([h['driver'], f"{h['force_request_n']:g}", f"{h['limit']}", f"{h['seconds']}", f"{f[1]:.2f}",
                      f"{f[0]:.2f}", f"{h['hold_states_under_0_5_n']} of {h['hold_states']:,}",
                      f"{h['hold_aperture_mm'][1]:.1f}", f"{h['overloads']}",
                      f"{h['temp'][0]:.1f} to {h['temp'][1]:.1f}"])
    tab3 = table(['Driver', 'Force request (N)', 'Torque limit in the hold', 'Hold (s)', 'Force estimate, median (N)',
                  'Force estimate, lowest (N)', 'State messages under 0.5 N', 'Aperture, median (mm)',
                  'Overload errors logged', 'Servo temperature, first to highest (°C)'], hrows,
                 num=tuple(range(1, 10)),
                 caption='Table 9.3. Holds of a soft object between the left gripper\'s pads, in the order of the runs '
                         '(hold_summary.py). Each run is GOLEM\'s sequence with 25 grip-hold ticks (55 calls) or 300 '
                         '(605 calls); no call failed. The temperature is the mean of the two servos.')
    h = {(v['driver'], v['force_request_n'], v['seconds']): v for v in holds.values()}
    m15, c15, c26 = h[('origin/main', 15.0, 5)], h[('ccd7d26', 15.0, 5)], h[('ccd7d26', 25.7, 5)]
    l15, l26 = h[('ccd7d26', 15.0, 60)], h[('ccd7d26', 25.7, 60)]
    d15 = dip('hold_left_ccd7d26_v2_rd0_60s_15N', l15['hold_force_n'][1])
    d26 = dip('hold_left_ccd7d26_v2_rd0_60s_25.7N', l26['hold_force_n'][1])
    n_pr = sum(len(seq[(v, s)]['calls']) for v in pr_runs for s in SIDES) + sum(
        v['calls'] for v in holds.values() if v['driver'] == 'ccd7d26')
    fig = figure(fig_holds(), 'Force estimate and aperture during two 60 s holds of a soft object',
                 'Figure 9.1. Force estimate per finger and aperture during the 60 s holds of Table 9.3, one state '
                 'message every 20 ms.')
    rng = lambda xs, fmt='{:.0f}': f"{fmt.format(min(xs))} to {fmt.format(max(xs))}"  # noqa: E731
    return (
        f"<p>On 2026-12-08 the code of pull requests 4 and 5 ran on both grippers of the lab's Unitree H1-2, and none "
        f"of the {n_pr:,} service calls made to its nodes failed. With the pull requests each {code('set_position')} "
        f"call to 50 mm or back to 106 mm returned in {rng(moves['pr'])} ms, and with origin/main in "
        f"{rng(moves['main'], '{:,.0f}')} ms (Table 9.2). During GOLEM's grip-hold ticks on an object the force "
        f"estimate was {c15['hold_force_n'][1]:.1f} N per finger at GOLEM's force request of 15 N. With origin/main "
        f"it was {m15['hold_force_n'][1]:.1f} N (Table 9.3). <a href=\"{GOLEM_PR}\">correlllab/GOLEM#97</a> moves "
        f"GOLEM's submodule to f3743e5 and raises its request to 25.7 N, which gave {c26['hold_force_n'][1]:.1f} N "
        f"per finger.</p>"
        f"<p>Each gripper has an OpenRB-150 board and two AX-12A servos. In GOLEM's "
        f"{code('h12_grippers.launch.py')} each board is named by its USB serial number, which ends in FF101F14 on "
        f"the left gripper and FF052729 on the right. Every run was made on pc4 with {code('runs/phase13_h12.sh')}. "
        f"GOLEM's launch file was started from a scratch workspace in ROS domain 96 with discovery on localhost "
        f"only, and GOLEM's checkout on pc4 was left unchanged. The node ran from origin/main, from 0398b32 or from "
        f"ccd7d26. 0398b32 was the head of pull request 5 before commit ae739ff changed the node's defaults, so its "
        f"node published the state at 10 Hz and had a default moving speed of 100. The {code('src')}, {code('firmware')} and "
        f"{code('tests')} directories of ccd7d26 equal those of f3743e5, the merge of both pull requests into "
        f"main.</p>"
        f"<p>The boards were found with a USB-to-Dynamixel sketch other than that of pull request 5, and the servos "
        f"with the factory return delay of 500 µs. A two-servo state read then took "
        f"{lr(lambda s: med(bus[(s, 'factory')], 'state_two_servos'))} ms on the left / right gripper (Table 9.1). "
        f"The old state callback of origin/main took "
        f"{lr(lambda s: med(calls[(s, 'factory')], 'legacy_state_10_reads'))} ms. With the sketch of pull request 5 "
        f"these medians changed by at most {shift:.0f} µs. At return delay 0 they fell to "
        f"{lr(lambda s: med(bus[(s, 'v2_rd0')], 'state_two_servos'))} ms and "
        f"{lr(lambda s: med(calls[(s, 'v2_rd0')], 'legacy_state_10_reads'))} ms. All four servos have had return "
        f"delay 0 since.</p>{tab1}"
        f"<p>GOLEM's sequence of calls (Section 7) was run on each gripper with {code('golem_sequence.py')} (Table "
        f"9.2). The moves of origin/main took as long at either return delay, because its {code('set_position')} "
        f"sleeps 11 ms per servo tick of travel (Section 3). The time of the first call depends on where the previous "
        f"run left the fingers, which was not recorded. The right gripper's first call took "
        f"{rng(first_right)} ms in the three runs of 0398b32 and "
        f"{sp_ms(seq[('ccd7d26_v2_rd0', 'right')], 0):.0f} ms with ccd7d26.</p>"
        f"<p>The node publishes no state while a {code('set_position')} call runs. Over a whole sequence the state "
        f"of ccd7d26 therefore arrived at "
        f"{lr(lambda s: seq[('ccd7d26_v2_rd0', s)]['summary']['state_rate_hz'], '{:.1f}')} Hz, and during the "
        f"grip-hold ticks at {lr(lambda s: tick_rate(seq[('ccd7d26_v2_rd0', s)]), '{:.1f}')} Hz. Its state "
        f"timer runs at 50 Hz. {code('golem_sequence.py')} spins its subscriber in a {code('MultiThreadedExecutor')}. On "
        f"wxie-pc such subscribers fell behind a 100 Hz topic (Section 7). Over 5 s without calls each node of "
        f"ccd7d26 used 5 to 6 % of one core of pc4 (CPU time from {code('/proc/<pid>/stat')}).</p>"
        f"<p>The left gripper's servos have angle limits of 301 to 580 and 440 to 721 ticks in EEPROM. The goals of "
        f"origin/main for 106 mm, 284 and 763 ticks, lie outside them. Its node therefore logged four angle-limit "
        f"errors per sequence, one per servo at each open, and the servos stopped at their limits. On the right "
        f"gripper the goals of origin/main for 106 mm lie 5° and 9° past the calibrated open stops. The pull "
        f"requests clamp each goal to the calibrated range. Over all runs the right gripper opened to "
        f"{rng(right_opens['pr'], '{:.1f}')} mm with the pull requests and to {rng(right_opens['main'], '{:.1f}')} "
        f"mm with origin/main.</p>{tab2}"
        f"<p>For Table 9.3 a soft object was placed between the left gripper's pads. {code('golem_sequence.py')} "
        f"then ran with {code('--force 15')}, GOLEM's request, or {code('--force 25.7')}, which gives torque limit "
        f"601, next to the node's default of 600. With origin/main the force estimate during the hold was "
        f"{m15['hold_force_n'][1]:.2f} N per finger, about the value at a present load of 200. That is the torque "
        f"limit that its {code('reset_overload')} writes at every tick. With ccd7d26 the estimate was "
        f"{c15['hold_force_n'][1]:.2f} N at 15 N and {c26['hold_force_n'][1]:.2f} N at 25.7 N, the values at "
        f"torque limits 341 and 601.</p>"
        f"<p>The node logged no overload error in the 5 s holds. In the 60 s holds it logged {l15['overloads']} at "
        f"15 N and {l26['overloads']} at 25.7 N, and none of the {l15['calls']} calls of either hold failed. The "
        f"force estimate stayed within {BAND_N} N of its median except in one interval of each 60 s hold (Figure "
        f"9.1). At 15 N, from {d15['t1']:.2f} to {d15['t2']:.2f} s, it fell to {d15['low']:.2f} N, and the aperture "
        f"rose from {d15['ap_before']:.1f} to {d15['ap'][1]:.1f} mm and returned. At 25.7 N, from {d26['t1']:.2f} "
        f"to {d26['t2']:.2f} s, it fell to {d26['low']:.1f} N. In that interval the right finger moved inward by "
        f"up to {d26['right_in']:.1f} mm and the left finger outward by up to {d26['left_out']:.1f} mm, as the "
        f"object slid toward the left finger.</p>"
        f"<p>The mean temperature of the two servos rose from {l26['temp'][0]:.1f} to {l26['temp'][1]:.1f} °C "
        f"during the 60 s hold at 25.7 N. During the 60 s hold at 15 N, made after it, it rose from "
        f"{l15['temp'][0]:.1f} to {l15['temp'][1]:.1f} °C. The temperature limit of the servos is 70 °C. The median "
        f"aperture was {l15['hold_aperture_mm'][1] - l26['hold_aperture_mm'][1]:.1f} mm smaller at 25.7 N than at "
        f"15 N. In the two holds at 15 N, before and after those at 25.7 N, it was "
        f"{c15['hold_aperture_mm'][1]:.1f} and {l15['hold_aperture_mm'][1]:.1f} mm.</p>{tab3}{fig}"
        f"<p>Both boards now run the sketch of pull request 5 (6d1ed93). Each stores its gripper's six finger angles "
        f"from {code('h12_grippers.launch.py')} with the label {code('h12 left')} or {code('h12 right')}. The "
        f"backups and the uploads were made with {code('openrb_flash.py')}, which passes {code('--port')} to bossac "
        f"on every call. Without {code('--port')} bossac scans every serial port, and the robot's e-stop Arduino "
        f"is on the same USB hub. Under GOLEM's launch file each node logged that the finger angles of the launch "
        f"parameters agree with the board within 0.5°. In a swap test each node was started on its port with the "
        f"other gripper's angles. It then logged one error that named all six angles and used the board's angles, "
        f"which {code('ros2 param get')} returned. origin/main ran on the new sketch without a failed call.</p>"
        f"<p>The sketch found on the boards could not be restored. The 1,200-baud touch that starts the bootloader "
        f"erases the first 256-byte row of the running sketch ({code('cores/arduino/Reset.cpp')} of board package "
        f"0.2.1). A backup read after the touch therefore lacks that row. The left board stayed in its bootloader "
        f"until the new sketch was written with {code('openrb_flash.py --usb-port')}. The images of both boards, "
        f"read after the touch, are identical ({code('data/phase13_h12/factory_sketch_after_touch.bin.gz')}). "
        f"Beyond row 0 they differ in 11,450 bytes from the board package's {code('usb_to_dynamixel')} example "
        f"built with package 0.2.1.</p>")


def reads_at_rdt0(loops, step_meta_rows, trk):
    """Status packets (reads) received at return delay 0 in the loops, the step sweep and the 5 mm tracking runs."""
    n = 0
    for r in loops:
        if r['rdt'] == 0:
            n += r['cycles'] * (10 if 'main' in r['what'] else 2)
    n += 2 * step_meta_rows
    n += sum(2 * (t['n'] - t['errors']) for k, t in trk.items() if k in ('A', 'B', 'C'))
    return n


def rdt_section(n_reads):
    cmd = 'PYTHONPATH=src python3 -m magpie_control.dxl_setup timing --port /dev/ttyACM0 --ids 1 2 --set-return-delay 0'
    return (
        f"<p>Both servos of the wxie-pc gripper have had return delay 0 since 2026-12-03. That gripper's "
        f"OpenRB-150 has a serial number ending in 0E1C, and its finger calibration is 86.6/148.4/168.3° and "
        f"129.4/145.2/211.4°. The command below "
        f"wrote register 5 in EEPROM and read it back; the value survives power cycles. The status return level "
        f"stays 2, so every instruction except SYNC_WRITE is still answered. At return delay 0 the loops, the step "
        f"sweep and the 5 mm tracking runs received {n_reads:,} status packets without a failure. The only "
        f"failures at return delay 0 were the restarts of servo 1 at torque limit 1023 (Section 5).</p>"
        f"<pre class=\"cmd\">{esc(cmd)}</pre>"
        f"<p>{code('--set-return-delay 250')} restores the factory value. Without {code('--set-return-delay')} "
        f"the command only prints each servo's return delay and status return level.</p>")


def future_section():
    ang = '86.6 148.4 168.3 129.4 145.2 211.4'

    def cmd(text):
        return f'<pre class="cmd">{esc(text)}</pre>'

    items = [
        f"Run {code('tests/grasp_hold.py')} with the 30 mm block between the pads at 2, 4 and 8 N, 30 s each, "
        f"with {code('--log')}. Its goal moves once per new value of the load register. If the mean force over "
        f"the second half stays within 10 % of the target in each run with no overload alarm, the goal position "
        f"sets the grip force. A steady error above 10 % or an alarm falsifies that." + cmd(
            f'python3 tests/grasp_hold.py --port /dev/ttyACM0 --finger-angles {ang} --aperture 60 --force 4 '
            f'--duration 30 --log grasp_block_4n.csv --viewer'),
        "To measure the grip force at a stall, centre a rigid 30 mm block between the pads and run the command "
        "below. It records "
        "the load for 5 s after each close, then the torque limit and torque enable registers. The torque limit "
        "caps the grip force if the steady load stays at or below the limit. A steady load above the limit, or an "
        "overload alarm below it, falsifies that." + cmd(
            f'python3 ax12_bench.py squeeze --allow-motion --finger-angles {ang} --squeeze-torques 100 200 400 1023 '
            f'--reps 3 --squeeze-s 5 --out data/squeeze_block.json.gz'),
        "To test whether the goal position can set the grip force, place the block, set torque limit 1023 and "
        "step the goal 0 to 40 ticks past the contact position. Record the load 1 s after each step, about seven refreshes of the register "
        "later. If the load rises in proportion to the offset up to about 32 ticks, the goal offset can set the "
        "grip force.",
        "Repeat the stall with register 18 set to 4 (overheating only) on both servos. If the "
        "servos then hold the block at the limit for 60 s below 70 °C, GOLEM's grip-hold loop can be removed.",
        "Read the rating of the 12 V supply and repeat the 4 Hz, 20 mm segment below at torque limits 800 and "
        "1023 with a supply of at least 5 A. If servo 1 no longer restarts at 1023 and the reported voltage stays "
        "above 11 V at both limits, the voltage drops of Table 5.2 came from the supply." + cmd(
            f'python3 ax12_bench.py track --allow-motion --finger-angles {ang} --speed 0 --torque 1023 --center 50 '
            f'--amplitude 20 --steps 0 --freqs 4 --mark-led --out data/track_supply.json.gz'),
        f"With <a href=\"{GOLEM_PR}\">correlllab/GOLEM#97</a> built on pc4, log the age of the latest gripper "
        f"state of each arm in GOLEM's skills node at every grip-hold tick of a grasp. If the age stays under "
        f"40 ms, two periods of the 50 Hz state, the skills node receives both grippers' state in time. Ages over "
        f"100 ms falsify that, and {code('state_rate_hz:=10')} then restores the old rate.",
        f"Make {code('Ax12.read_state')} raise {code('Ax12CommError')} for a present "
        "load or speed above 2047 or a position above 1023. Then count such reads in the 20 mm tracking run. In "
        "a 10-minute run of a 2 mm sine centred where one finger crosses 511 and 512, count the positions that "
        "differ by 256 ticks from both neighbours. If such torn reads recur, re-read a position that jumps by 256 "
        "ticks.",
        "Write firmware for the OpenRB-150 that reads both servos and sends their 22 state bytes in one USB "
        "transfer per cycle. Target: the state of both servos at 1 kHz with a p99 of 1 ms.",
    ]
    return '<ol>' + ''.join(f'<li>{x}</li>' for x in items) + '</ol>'


def files_section():
    d = 'docs/experiments/20261203-ax12_bandwidth'
    items = [
        (f'{d}/20261203-ax12_control_bandwidth.html', 'this page'),
        (f'{d}/build_page.py, analysis.py, page.template.html, texsvg_cache.json',
         'the builder and the numbers; python3 build_page.py rebuilds the page'),
        (f'{d}/ax12_bench.py', 'every bench measurement (info, bus, calls, loop, step, squeeze, track)'),
        (f'{d}/ros_check.py', 'the ROS checks of gripper_node'),
        (f'{d}/golem_sequence.py', "GOLEM's sequence of service calls against a running node (Tables 7.2, 9.2 "
                                   "and 9.3)"),
        (f'{d}/hold_summary.py', 'the numbers of each hold run (Table 9.3)'),
        (f'{d}/chunk_probe.py', 'state reads after an idle gap (Table 2.2)'),
        (f'{d}/servo_state.py', "saves and restores the servos' RAM settings and position around a run"),
        (f'{d}/openrb_flash.py', 'backs up or replaces the sketch of one OpenRB-150 with bossac, on its port only'),
        (f'{d}/runs/', 'the command line of every run on wxie-pc: phase0.sh, typed by hand, phase1.sh to '
                       'phase8.sh, phase11.sh (the runs of Table 5.2 at 16:18) and phase12.sh (Table 7.2) with their '
                       'logs; phase13_h12.sh, the runs on pc4 (Section 9)'),
        (f'{d}/README_grasp_hold.md', 'how to run tests/grasp_hold.py on wxie-pc'),
        (f'{d}/data/', 'one gzipped JSON file per run on wxie-pc: settings, the servos\' control tables and raw '
                       'samples'),
        (f'{d}/data/phase13_h12/', 'the runs on pc4 as JSON, with the launch logs and the image read from the '
                                   'boards after the touch'),
        ('src/magpie_control/ax12.py, gripper.py, gripper_node.py, dxl_setup.py, board_calibration.py',
         'the change'),
        ('firmware/openrb_gripper_bridge/', 'the sketch of pull request 5, which stores the finger angles on the '
                                            'board'),
        ('tests/grasp_hold.py', 'a grasp at a set force per finger, with a live plot (--viewer)'),
        ('tests/test_ax12_streaming.py, test_grasp_hold.py, test_gripper_node.py, test_node_calibration.py, '
         'test_board_calibration.py',
         '60 tests against a simulated bus and a simulated board; the 21 of test_gripper_node.py and '
         'test_node_calibration.py start the node'),
    ]
    return '<ul>' + ''.join(f'<li>{code(p)}: {w}</li>' for p, w in items) + '</ul>'


# ------------------------------------------------------------------ build

def build():
    b = A.bus()
    c = A.calls()
    loops = A.loops()
    step_meta, records = A.step_trials()
    tab = A.step_table(records)
    upd = A.register_updates()
    trk = A.tracks()
    diag = []
    for name in ('track_diag_4hz_a20_t1023', 'track_diag_4hz_a20_t400'):
        res = A.load(name)['results']
        ci = {k: i for i, k in enumerate(res['columns'])}
        ok = [r for r in res['rows'] if not r[ci['error']]]
        volts = np.array([[r[ci['voltage_left']], r[ci['voltage_right']]] for r in ok])
        diag.append({'errors': res['errors'], 'missed': res['missed_periods'],
                     'vmin': volts.min(axis=0), 'vmed': np.median(volts, axis=0),
                     'err_ids': sorted({int(m) for e in res.get('error_messages', [])
                                        for m in re.findall(r'id (\d+)', str(e))}),
                     'bad_l': sum(r[ci['load_raw_left']] > 2047 for r in ok),
                     'bad_r': sum(r[ci['load_raw_right']] > 2047 for r in ok),
                     'led_end': res['led_reads'][-1][2] if res.get('led_reads') else None})
    limits = []
    for name in ('track_diag_4hz_a20_t1023', 'track_diag_4hz_a20_t400', 'track_diag_4hz_a20_t400_p11',
                 'track_diag_4hz_a20_t600_p11', 'track_diag_4hz_a20_t800_p11'):
        if not A.exists(name):
            continue
        d, tr = A.load(name), A.track(name)
        res = d['results']
        ci = {k: i for i, k in enumerate(res['columns'])}
        volts = np.array([[r[ci['voltage_left']], r[ci['voltage_right']]] for r in res['rows'] if not r[ci['error']]])
        limits.append({'started': d['meta']['started'][11:19], 'torque': d['meta']['torque'],
                       'vmin': volts.min(axis=0), 'gain': tr['sines'][0]['gain'], 'n': tr['sines'][0]['n'],
                       'errors': res['errors'], 'missed': res['missed_periods'],
                       'led_end': res['led_reads'][-1][2] if res.get('led_reads') else None})
    sq = A.squeeze()
    rm = A.ros('ros_main')
    r10, r100 = A.ros('ros_final_default'), A.ros('ros_final_100hz')
    subs = {1: [A.ros(n)['idle'] for n in ('ros_branch_idle_single', 'ros_final_100hz')],
            2: [A.ros(n)['idle'] for n in ('ros_branch', 'ros_branch_idle_multi', 'ros_branch_idle_multi2')],
            8: [A.ros('ros_branch_idle_multi8')['idle']]}
    cpu = {'origin_main': 0.0673, 'branch': 0.1786}       # runs/phase5.log: /proc/<pid>/stat over 30 s
    torque_test = f"{code('runs/phase6.sh')}"
    step_rows = sum(len(t['rows']) for t in A.load('step_rdt0')['results']['trials'])
    a_x, b_x = crossing(trk['A']['sines']), crossing(trk['B']['sines'])
    seq, holds = h12_numbers()
    hold_medians = {'c15': holds['hold_left_ccd7d26_v2_rd0_15N']['hold_force_n'][1],
                    'm15': holds['hold_left_main_v2_rd0_15N']['hold_force_n'][1]}
    v = {
        'TITLE': esc(TITLE),
        'BYLINE': f"{DATE}, with the H1-2 on 2026-12-08. The MAGPIE gripper on wxie-pc and the two grippers of the "
                  f"Unitree H1-2. Branches {code('ax12-bandwidth')} and {code('openrb-calibration')} of "
                  f"<a href=\"{REPO}\">correlllab/magpie_control</a>, <a href=\"{REPO}/pull/4\">pull request 4</a> "
                  f"and <a href=\"{REPO}/pull/5\">pull request 5</a>, merged into main as f3743e5, against "
                  f"origin/main f215020.",
        'LEDE': lede(c, loops, tab, rm, a_x, b_x, hold_medians),
        'TERMS': terms(),
        'CHANGES': changes(),
        'BUS': bus_section(b),
        'CALLS': calls_section(c, loops),
        'STEP': step_section(records, tab, upd),
        'TRACK': track_section(trk, diag, r100['stream'], limits),
        'FORCE': force_section(tab, sq, torque_test),
        'ROS': ros_section(rm, r10, r100, subs, cpu, trk),
        'RDT': rdt_section(reads_at_rdt0(loops, step_rows, trk)),
        'H12': h12_section(seq, holds),
        'FUTURE': future_section(),
        'FILES': files_section(),
        'TEX_CSS': texsvg.CSS,
    }
    page = TEMPLATE.read_text()
    for key, val in v.items():
        page = page.replace('{{' + key + '}}', str(val))
    left = re.findall(r'\{\{[A-Z_0-9]+\}\}', page)
    if left:
        raise ValueError(f'unresolved placeholders: {left}')
    page = render_tex(page)
    page = retro_style.apply(page)
    for hook in (getattr(retro_style, '_refresh_indices', None), getattr(retro_style, '_link_written_films', None)):
        if hook is not None:
            atexit.unregister(hook)                 # they refresh the hand repository's indices
    summary = '. '.join(re.sub(r'<[^>]+>', '', v['LEDE']).split('. ')[:2]).strip().rstrip('.')
    meta = (f'<meta name="docs-topic" content="gripper">\n<meta name="docs-date" content="{DATE}">\n'
            f'<meta name="docs-summary" content="{html.escape(summary, quote=True)}.">\n')
    page = page.replace('</title>', '</title>\n' + meta, 1)
    OUT.write_text(page)
    print('wrote', OUT.relative_to(HERE.parents[2]), f'{len(page) / 1e6:.2f} MB')


if __name__ == '__main__':
    build()
