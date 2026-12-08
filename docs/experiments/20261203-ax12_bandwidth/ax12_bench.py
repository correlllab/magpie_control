#!/usr/bin/env python3
"""Timing and response measurements for the MAGPIE gripper's AX-12 servos.

The data on 20261203-ax12_control_bandwidth.html were taken with this script.
magpie_control must be importable (installed, or PYTHONPATH=<checkout>/src).
Each command writes one JSON file (gzipped when the name ends in .gz) with the
run's settings and raw samples. Commands only read unless --allow-motion is
given; with it they may enable torque, write goals and move the fingers, and
on exit they return the fingers to their starting positions and restore
torque enable, moving speed and torque limit.

    python3 ax12_bench.py info  --out info.json
    python3 ax12_bench.py bus   --out bus.json [--allow-motion]
    python3 ax12_bench.py calls --out calls.json --finger-angles ... [--allow-motion]
    python3 ax12_bench.py loop  --out loop.json --rate 100 --duration 60 [--legacy | --hold]
    python3 ax12_bench.py step  --out step.json.gz --allow-motion --finger-angles ...
    python3 ax12_bench.py squeeze --out squeeze.json.gz --allow-motion --finger-angles ...
    python3 ax12_bench.py track --out track.json.gz --allow-motion --finger-angles ...

Nothing else may use the port meanwhile (gripper_node, Dynamixel Wizard, a notebook).

bus    one transaction type at a time, back to back: 2-byte read, 11-byte state
       read, two-servo state, and with --allow-motion a SYNC_WRITE and an
       acknowledged write of the goal already held (no motion).
calls  Gripper methods: the 10-read state sequence of gripper_node before this
       change, get_aperture, read_state, and with --allow-motion
       set_goal_aperture (three ways) and command_aperture for 1 mm and 5 mm moves.
loop   fixed-rate loop on a monotonic deadline (missed periods are skipped):
       read_state, or the 10-read sequence with --legacy; --hold adds a
       SYNC_WRITE of the starting positions each cycle.
step   both fingers step between two crank angles by SYNC_WRITE and are
       sampled back to back (about 1 kHz), for each torque limit, moving speed,
       step size and direction.
squeeze  both fingers close from --squeeze-open-deg to the closed stops at each
       torque limit and are sampled for --squeeze-s; with a rigid block between
       the pads this shows whether the load stays at the torque limit or the
       overload alarm turns torque off.
track  streams command_aperture at --rate while reading state: steps, then sines.
"""

from __future__ import annotations

import argparse
import gzip
import json
import math
import os
import platform
import socket
import statistics
import time
from importlib import metadata

from dynamixel_sdk import COMM_SUCCESS

from magpie_control.ax12 import Ax12

ADDR_TORQUE_ENABLE = 24
ADDR_LED = 25
ADDR_GOAL_POSITION = 30
ADDR_MOVING_SPEED = 32
ADDR_TORQUE_LIMIT = 34
ADDR_PRESENT_POSITION = 36
ADDR_MOVING = 46
OVERLOAD_BIT = 0x20

# Register name -> (address, bytes) for the configuration dump.
CONFIG_REGISTERS = {
    'model_number': (0, 2), 'firmware': (2, 1), 'id': (3, 1), 'baud_register': (4, 1),
    'return_delay': (5, 1), 'cw_angle_limit': (6, 2), 'ccw_angle_limit': (8, 2),
    'temperature_limit': (11, 1), 'min_voltage': (12, 1), 'max_voltage': (13, 1),
    'max_torque': (14, 2), 'status_return_level': (16, 1), 'alarm_led': (17, 1),
    'alarm_shutdown': (18, 1), 'torque_enable': (24, 1), 'cw_compliance_margin': (26, 1),
    'ccw_compliance_margin': (27, 1), 'cw_compliance_slope': (28, 1),
    'ccw_compliance_slope': (29, 1), 'goal_position': (30, 2), 'moving_speed': (32, 2),
    'torque_limit': (34, 2), 'present_position': (36, 2), 'present_speed': (38, 2),
    'present_load': (40, 2), 'present_voltage': (42, 1), 'present_temperature': (43, 1),
    'moving': (46, 1), 'lock': (47, 1), 'punch': (48, 2),
}


def summary(values_us):
    """Median, nearest-rank percentiles, maximum and mean of durations in microseconds."""
    if not values_us:
        return {'n': 0}
    ordered = sorted(values_us)
    n = len(ordered)

    def quantile(q):
        return ordered[min(n - 1, int(math.ceil(q * n)) - 1)]

    return {
        'n': n,
        'median_us': round(statistics.median(ordered), 1),
        'p95_us': round(quantile(0.95), 1),
        'p99_us': round(quantile(0.99), 1),
        'max_us': round(ordered[-1], 1),
        'mean_us': round(statistics.fmean(ordered), 1),
    }


def usb_device(port):
    """USB vendor, product and serial of a tty from sysfs (Linux), when available."""
    info = {}
    path = os.path.realpath(f'/sys/class/tty/{os.path.basename(os.path.realpath(port))}/device')
    for _ in range(4):
        path = os.path.dirname(path)
        if os.path.exists(os.path.join(path, 'idVendor')):
            for key in ('idVendor', 'idProduct', 'manufacturer', 'product', 'serial', 'speed'):
                try:
                    with open(os.path.join(path, key)) as f:
                        info[key] = f.read().strip()
                except OSError:
                    pass
            break
    return info


def connect(args):
    Ax12.DEVICENAME = args.port
    Ax12.BAUDRATE = args.baud
    Ax12.connect()
    if args.blocking_reads is not None:
        Ax12.portHandler.ser.timeout = args.blocking_reads
    return [Ax12(motor_id) for motor_id in args.ids]


def read_register(motor, address, size):
    """One acknowledged read; raises on a communication failure."""
    reader = Ax12.packetHandler.read1ByteTxRx if size == 1 else Ax12.packetHandler.read2ByteTxRx
    value, comm_result, _ = reader(Ax12.portHandler, motor.id, address)
    if comm_result != COMM_SUCCESS:
        raise IOError(f'id {motor.id} address {address}: {Ax12.packetHandler.getTxRxResult(comm_result)}')
    return value


def write_register(motor, address, size, value):
    writer = Ax12.packetHandler.write1ByteTxRx if size == 1 else Ax12.packetHandler.write2ByteTxRx
    comm_result, _ = writer(Ax12.portHandler, motor.id, address, value)
    if comm_result != COMM_SUCCESS:
        raise IOError(f'id {motor.id} address {address}: {Ax12.packetHandler.getTxRxResult(comm_result)}')


def config_table(motor):
    """Decode the registers of CONFIG_REGISTERS from one 50-byte read."""
    data, comm_result, dxl_error = Ax12.packetHandler.readTxRx(Ax12.portHandler, motor.id, 0, 50)
    if comm_result != COMM_SUCCESS or len(data) != 50:
        raise IOError(f'id {motor.id}: control table read failed')
    table = {name: (data[a] if n == 1 else data[a] | (data[a + 1] << 8))
             for name, (a, n) in CONFIG_REGISTERS.items()}
    table['status_error'] = dxl_error
    return table


def run_meta(args, motors):
    sdk_version = 'unknown'
    for name in ('dynamixel-sdk', 'dynamixel_sdk'):
        try:
            sdk_version = metadata.version(name)
            break
        except metadata.PackageNotFoundError:
            pass
    return {
        'command': args.command,
        'label': args.label,
        'started': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
        'host': socket.gethostname(),
        'kernel': platform.release(),
        'python': platform.python_version(),
        'dynamixel_sdk': sdk_version,
        'port': args.port,
        'baud': args.baud,
        'ids': args.ids,
        'blocking_reads_s': args.blocking_reads,
        'usb': usb_device(args.port),
        'servos': {motor.id: config_table(motor) for motor in motors},
        'finger_angles': args.finger_angles,
    }


class SafeState:
    """Record torque enable, speed, torque limit and position; put them back on exit."""

    def __init__(self, motors):
        self.motors = motors
        self.saved = {}
        for motor in motors:
            self.saved[motor.id] = {
                'torque_enable': read_register(motor, ADDR_TORQUE_ENABLE, 1),
                'moving_speed': read_register(motor, ADDR_MOVING_SPEED, 2),
                'torque_limit': read_register(motor, ADDR_TORQUE_LIMIT, 2),
                'position': read_register(motor, ADDR_PRESENT_POSITION, 2),
            }

    def hold_here(self, speed, torque_limit):
        """Set speed and torque limit, then make the present position the goal (enables torque)."""
        for motor in self.motors:
            write_register(motor, ADDR_MOVING_SPEED, 2, speed)
            write_register(motor, ADDR_TORQUE_LIMIT, 2, torque_limit)
            write_register(motor, ADDR_GOAL_POSITION, 2, read_register(motor, ADDR_PRESENT_POSITION, 2))

    def restore(self, settle_s=4.0):
        for motor in self.motors:
            write_register(motor, ADDR_MOVING_SPEED, 2, 100)
            write_register(motor, ADDR_TORQUE_LIMIT, 2, 400)
            write_register(motor, ADDR_TORQUE_ENABLE, 1, 1)
            write_register(motor, ADDR_GOAL_POSITION, 2, self.saved[motor.id]['position'])
        deadline = time.monotonic() + settle_s
        while time.monotonic() < deadline:
            time.sleep(0.05)
            if not any(read_register(m, ADDR_MOVING, 1) for m in self.motors):
                break
        for motor in self.motors:
            saved = self.saved[motor.id]
            write_register(motor, ADDR_TORQUE_ENABLE, 1, saved['torque_enable'])
            write_register(motor, ADDR_MOVING_SPEED, 2, saved['moving_speed'])
            write_register(motor, ADDR_TORQUE_LIMIT, 2, saved['torque_limit'])


def time_calls(fn, n):
    """Call fn n times back to back; return per-call durations (us), failures and CPU time per call."""
    durations, failures = [], 0
    cpu0 = time.process_time_ns()
    for _ in range(n):
        t0 = time.perf_counter_ns()
        try:
            ok = fn()
        except Exception:
            ok = False
        durations.append((time.perf_counter_ns() - t0) / 1e3)
        if ok is False:
            failures += 1
    cpu_us = (time.process_time_ns() - cpu0) / 1e3 / n
    return {'summary': summary(durations), 'failures': failures,
            'cpu_us_per_call': round(cpu_us, 1), 'samples_us': [round(d, 1) for d in durations]}


def sdk_ok(result):
    """True when an SDK call's (data, comm, error) or (comm, error) reports success."""
    comm = result[1] if len(result) == 3 else result[0]
    return comm == COMM_SUCCESS


def cmd_info(args):
    motors = connect(args)
    try:
        return {'meta': run_meta(args, motors)}
    finally:
        Ax12.disconnect()


def cmd_bus(args):
    motors = connect(args)
    port, packet = Ax12.portHandler, Ax12.packetHandler
    first = motors[0]
    out = {'meta': run_meta(args, motors), 'results': {}}
    res = out['results']
    streaming = hasattr(Ax12, 'read_state')
    try:
        res['read2_position'] = time_calls(
            lambda: sdk_ok(packet.read2ByteTxRx(port, first.id, ADDR_PRESENT_POSITION)), args.n)
        res['read11_state'] = time_calls(
            lambda: sdk_ok(packet.readTxRx(port, first.id, ADDR_PRESENT_POSITION, 11)), args.n)
        if streaming:
            res['state_two_servos'] = time_calls(lambda: [m.read_state() for m in motors] and True, args.n)
        if args.allow_motion:
            safe = SafeState(motors)
            try:
                safe.hold_here(args.speed, args.torque)
                goals = {m.id: read_register(m, ADDR_GOAL_POSITION, 2) for m in motors}
                if streaming:
                    res['sync_write_hold'] = time_calls(
                        lambda: Ax12.sync_write_goal_positions(goals) or True, args.n)

                    def cycle():
                        for m in motors:
                            m.read_state()
                        Ax12.sync_write_goal_positions(goals)
                        return True
                    res['cycle_state_and_sync_write'] = time_calls(cycle, args.n)
                res['write2_ack_hold'] = time_calls(
                    lambda: sdk_ok(packet.write2ByteTxRx(port, first.id, ADDR_GOAL_POSITION, goals[first.id])),
                    args.n)
            finally:
                safe.restore()
        return out
    finally:
        Ax12.disconnect()


def make_gripper(args):
    from magpie_control.gripper import Gripper
    import magpie_control.gripper as gripper_module
    kwargs = {}
    if args.finger_angles:
        names = ('finger1theta_min', 'finger1theta_90', 'finger1theta_max',
                 'finger2theta_min', 'finger2theta_90', 'finger2theta_max')
        kwargs = dict(zip(names, args.finger_angles))
    gripper = Gripper(servoport=args.port, **kwargs)
    if args.blocking_reads is not None:
        Ax12.portHandler.ser.timeout = args.blocking_reads
    return gripper, gripper_module.__file__


def legacy_state(gripper):
    """The reads gripper_node.publish_state made before the streaming change (10 reads)."""
    gripper.get_aperture()
    gripper.get_force(finger='both')
    gripper.get_temp(finger='both')
    gripper.get_aperture(finger='right')
    gripper.get_aperture(finger='left')
    return True


def wait_until_still(motors, timeout_s=3.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if not any(read_register(m, ADDR_MOVING, 1) for m in motors):
            return
        time.sleep(0.02)


def cmd_calls(args):
    gripper, module_file = make_gripper(args)
    motors = [gripper.Finger1, gripper.Finger2]
    out = {'meta': run_meta(args, motors), 'results': {}}
    out['meta']['gripper_module'] = module_file
    res = out['results']
    try:
        res['legacy_state_10_reads'] = time_calls(lambda: legacy_state(gripper), args.n)
        res['get_aperture'] = time_calls(lambda: gripper.get_aperture() is not None, args.n)
        if hasattr(gripper, 'read_state'):
            res['read_state'] = time_calls(lambda: gripper.read_state() is not None, args.n)
        if args.allow_motion:
            safe = SafeState(motors)
            try:
                safe.hold_here(args.speed, args.torque)
                base = args.move_base
                variants = [
                    ('set_goal_aperture_default', lambda x: gripper.set_goal_aperture(x)),
                    ('set_goal_aperture_no_record', lambda x: gripper.set_goal_aperture(x, record_load=False)),
                    ('set_goal_aperture_no_wait',
                     lambda x: gripper.set_goal_aperture(x, record_load=False, disable_wait=True)),
                ]
                if hasattr(gripper, 'command_aperture'):
                    variants.append(('command_aperture', lambda x: gripper.command_aperture(x)))
                for step in args.move_steps:
                    gripper.set_goal_aperture(base, record_load=False)
                    wait_until_still(motors)
                    for name, call in variants:
                        durations = []
                        for i in range(args.moves):
                            target = base + step if i % 2 == 0 else base
                            t0 = time.perf_counter_ns()
                            call(target)
                            durations.append((time.perf_counter_ns() - t0) / 1e3)
                            wait_until_still(motors)
                        res[f'{name}_{step:g}mm'] = {'summary': summary(durations),
                                                     'samples_us': [round(d, 1) for d in durations]}
            finally:
                safe.restore()
        return out
    finally:
        gripper.disconnect()


def cmd_loop(args):
    if args.hold and not args.allow_motion:
        raise SystemExit('--hold writes goal positions: add --allow-motion')
    gripper, module_file = make_gripper(args)
    motors = [gripper.Finger1, gripper.Finger2]
    out = {'meta': run_meta(args, motors), 'results': {}}
    out['meta'].update(gripper_module=module_file, rate_hz=args.rate, duration_s=args.duration,
                       mode='legacy' if args.legacy else 'read_state', hold=args.hold)
    safe = SafeState(motors) if args.hold else None
    period_ns = int(1e9 / args.rate)
    starts, lateness, durations, errors = [], [], [], []
    missed = 0
    try:
        hold_goals = None
        if args.hold:
            safe.hold_here(args.speed, args.torque)
            hold_goals = {m.id: read_register(m, ADDR_PRESENT_POSITION, 2) for m in motors}
        cpu0 = time.process_time_ns()
        t_begin = time.perf_counter_ns()
        t_end = t_begin + int(args.duration * 1e9)
        t_next = t_begin + period_ns
        while t_next < t_end:
            now = time.perf_counter_ns()
            if t_next > now:
                time.sleep((t_next - now) / 1e9)
            t0 = time.perf_counter_ns()
            error = 0
            try:
                if args.legacy:
                    legacy_state(gripper)
                else:
                    gripper.read_state()
                    if hold_goals is not None:
                        Ax12.sync_write_goal_positions(hold_goals)
            except Exception:
                error = 1
            t1 = time.perf_counter_ns()
            starts.append((t0 - t_begin) / 1e3)
            lateness.append((t0 - t_next) / 1e3)
            durations.append((t1 - t0) / 1e3)
            errors.append(error)
            t_next += period_ns
            if t1 > t_next:
                skip = (t1 - t_next) // period_ns + 1
                missed += skip
                t_next += skip * period_ns
        cpu_s = (time.process_time_ns() - cpu0) / 1e9
        elapsed_s = (time.perf_counter_ns() - t_begin) / 1e9
        on_time = sum(1 for d, l in zip(durations, lateness) if l + d <= period_ns / 1e3)
        out['results'] = {
            'cycles': len(durations),
            'scheduled_periods': len(durations) + missed,
            'missed_periods': missed,
            'errors': sum(errors),
            'achieved_rate_hz': round(len(durations) / elapsed_s, 2),
            'finished_within_period': on_time,
            'cpu_fraction_of_one_core': round(cpu_s / elapsed_s, 3),
            'duration': summary(durations),
            'start_lateness': summary(lateness),
            'samples': {'start_us': [round(s, 1) for s in starts],
                        'duration_us': [round(d, 1) for d in durations],
                        'lateness_us': [round(x, 1) for x in lateness],
                        'error': errors},
        }
        return out
    finally:
        if safe is not None:
            safe.restore()
        gripper.disconnect()


def crank_to_ticks(args, crank_deg):
    """Goal positions of both fingers for one crank angle from the parallel pose (+ opens)."""
    l_par, r_par = args.finger_angles[1], args.finger_angles[4]
    return (int(round((l_par - crank_deg) * 1023 / 300)), int(round((r_par + crank_deg) * 1023 / 300)))


def sample_until_still(motors, t_cmd_ns, max_s, still_s):
    """Read both servos back to back until neither has moved for still_s, or max_s passes."""
    rows = []
    last_change = time.perf_counter_ns()
    last_pos = None
    deadline = t_cmd_ns + int(max_s * 1e9)
    while time.perf_counter_ns() < deadline:
        states = [m.read_state() for m in motors]
        mid = [(s.t_start_ns + s.t_end_ns) // 2 for s in states]
        pos = tuple(s.position for s in states)
        rows.append([(mid[0] - t_cmd_ns) // 1000, (mid[1] - t_cmd_ns) // 1000,
                     pos[0], pos[1], states[0].speed_raw, states[1].speed_raw,
                     states[0].load_raw, states[1].load_raw,
                     int(states[0].moving), int(states[1].moving),
                     states[0].hw_error, states[1].hw_error])
        if pos != last_pos:
            last_pos, last_change = pos, mid[1]
        elif mid[1] - last_change > still_s * 1e9 and not any(s.moving for s in states):
            break
    return rows


def cmd_step(args):
    if not args.allow_motion or not args.finger_angles:
        raise SystemExit('step moves the fingers: add --allow-motion and --finger-angles')
    motors = connect(args)
    out = {'meta': run_meta(args, motors), 'results': {
        'columns': ['t_left_us', 't_right_us', 'position_left', 'position_right',
                    'speed_raw_left', 'speed_raw_right', 'load_raw_left', 'load_raw_right',
                    'moving_left', 'moving_right', 'hw_error_left', 'hw_error_right'],
        'trials': []}}
    safe = SafeState(motors)
    try:
        safe.hold_here(100, 400)
        for speed in args.step_speeds:
            for torque in args.step_torques:
                for size in args.step_sizes:
                    low = args.step_center - size / 2.0
                    high = args.step_center + size / 2.0
                    for motor in motors:
                        write_register(motor, ADDR_MOVING_SPEED, 2, speed)
                        write_register(motor, ADDR_TORQUE_LIMIT, 2, torque)
                    left, right = crank_to_ticks(args, low)
                    Ax12.sync_write_goal_positions({motors[0].id: left, motors[1].id: right})
                    sample_until_still(motors, time.perf_counter_ns(), 3.0, 0.15)
                    for rep in range(args.reps):
                        for direction, (start, end) in (('open', (low, high)), ('close', (high, low))):
                            left, right = crank_to_ticks(args, end)
                            t_cmd = time.perf_counter_ns()
                            Ax12.sync_write_goal_positions({motors[0].id: left, motors[1].id: right})
                            t_sent = time.perf_counter_ns()
                            rows = sample_until_still(motors, t_cmd, args.step_max_s, 0.1)
                            overload = any(r[10] & OVERLOAD_BIT or r[11] & OVERLOAD_BIT for r in rows)
                            trial = {
                                'speed': speed, 'torque_limit': torque, 'size_deg': size,
                                'direction': direction, 'rep': rep, 'from_deg': start, 'to_deg': end,
                                'goal_left': left, 'goal_right': right,
                                'sync_write_us': round((t_sent - t_cmd) / 1e3, 1),
                                'overload': overload, 'rows': rows}
                            if overload:
                                # The registers as the alarm left them, then the trial's settings again.
                                trial['after_overload'] = {
                                    'torque_limit': [read_register(m, ADDR_TORQUE_LIMIT, 2) for m in motors],
                                    'torque_enable': [read_register(m, ADDR_TORQUE_ENABLE, 1) for m in motors]}
                                for motor in motors:
                                    write_register(motor, ADDR_TORQUE_LIMIT, 2, torque)
                                    write_register(motor, ADDR_TORQUE_ENABLE, 1, 1)
                            out['results']['trials'].append(trial)
                            time.sleep(0.1)
                    print(f'speed {speed} torque {torque} size {size}: done', flush=True)
        return out
    finally:
        safe.restore()
        Ax12.disconnect()


def cmd_squeeze(args):
    if not args.allow_motion or not args.finger_angles:
        raise SystemExit('squeeze moves the fingers: add --allow-motion and --finger-angles')
    motors = connect(args)
    # The closed stops (left closes toward larger ticks, right toward smaller), inside the angle limits.
    closed = (int(math.floor(args.finger_angles[2] * 1023 / 300)),
              int(math.ceil(args.finger_angles[3] * 1023 / 300)))
    start = crank_to_ticks(args, args.squeeze_open_deg)
    out = {'meta': run_meta(args, motors), 'results': {
        'columns': ['t_left_us', 't_right_us', 'position_left', 'position_right',
                    'speed_raw_left', 'speed_raw_right', 'load_raw_left', 'load_raw_right',
                    'moving_left', 'moving_right', 'hw_error_left', 'hw_error_right'],
        'closed_goals': closed, 'start_goals': start, 'trials': []}}
    ids = [m.id for m in motors]
    safe = SafeState(motors)
    try:
        safe.hold_here(100, 400)
        for torque in args.squeeze_torques:
            for rep in range(args.reps):
                for motor in motors:
                    write_register(motor, ADDR_MOVING_SPEED, 2, 100)
                    write_register(motor, ADDR_TORQUE_LIMIT, 2, 400)
                    write_register(motor, ADDR_TORQUE_ENABLE, 1, 1)
                Ax12.sync_write_goal_positions(dict(zip(ids, start)))
                sample_until_still(motors, time.perf_counter_ns(), 3.0, 0.15)
                for motor in motors:
                    write_register(motor, ADDR_MOVING_SPEED, 2, args.squeeze_speed)
                    write_register(motor, ADDR_TORQUE_LIMIT, 2, torque)
                t_cmd = time.perf_counter_ns()
                Ax12.sync_write_goal_positions(dict(zip(ids, closed)))
                rows = sample_until_still(motors, t_cmd, args.squeeze_s, float('inf'))
                trial = {'torque_limit': torque, 'speed': args.squeeze_speed, 'rep': rep,
                         'overload': any(r[10] & OVERLOAD_BIT or r[11] & OVERLOAD_BIT for r in rows),
                         'after': {'torque_limit': [read_register(m, ADDR_TORQUE_LIMIT, 2) for m in motors],
                                   'torque_enable': [read_register(m, ADDR_TORQUE_ENABLE, 1) for m in motors]},
                         'rows': rows}
                out['results']['trials'].append(trial)
                last = rows[-1]
                print(f"torque {torque} rep {rep}: end positions {last[2]} {last[3]}, loads {last[6]} {last[7]}, "
                      f"overload {trial['overload']}, registers after {trial['after']}", flush=True)
        return out
    finally:
        safe.restore()
        Ax12.disconnect()


def track_profile(args):
    """List of (segment name, duration s, function of segment time -> aperture mm)."""
    center, amp = args.center, args.amplitude
    segments = [('settle', 2.0, lambda t: center - amp)]
    for _ in range(args.steps):
        segments.append(('step_up', args.step_hold, lambda t: center + amp))
        segments.append(('step_down', args.step_hold, lambda t: center - amp))
    for f in args.freqs:
        segments.append((f'pre_{f:g}hz', 1.0, lambda t: center))
        cycles = max(args.min_cycles, int(math.ceil(args.sine_seconds * f)))
        segments.append((f'sine_{f:g}hz', cycles / f,
                         lambda t, f=f: center + amp * math.sin(2 * math.pi * f * t)))
    return segments


def cmd_track(args):
    if not args.allow_motion:
        raise SystemExit('track moves the fingers: add --allow-motion')
    gripper, module_file = make_gripper(args)
    motors = [gripper.Finger1, gripper.Finger2]
    out = {'meta': run_meta(args, motors), 'results': {}}
    segments = track_profile(args)
    out['meta'].update(gripper_module=module_file, rate_hz=args.rate, speed=args.speed,
                       torque=args.torque, center_mm=args.center, amplitude_mm=args.amplitude,
                       freqs_hz=args.freqs, step_hold_s=args.step_hold,
                       segments=[(name, round(duration, 4)) for name, duration, _ in segments])
    safe = SafeState(motors)
    period_ns = int(1e9 / args.rate)
    rows = []
    messages = []
    led_reads = []
    missed = 0

    def read_leds(tag):
        values = []
        for motor in motors:
            try:
                values.append(read_register(motor, ADDR_LED, 1))
            except IOError:
                values.append(None)
        led_reads.append([tag, round((time.perf_counter_ns() - t_begin) / 1e3, 1), values])

    try:
        safe.hold_here(args.speed, args.torque)
        if args.mark_led:
            # The LED register is RAM and reads 0 after a servo restarts.
            for motor in motors:
                write_register(motor, ADDR_LED, 1, 1)
        t_begin = time.perf_counter_ns()
        t_next = t_begin
        for seg_index, (name, duration, fn) in enumerate(segments):
            seg_start = t_next
            seg_end = seg_start + int(duration * 1e9)
            while t_next < seg_end:
                now = time.perf_counter_ns()
                if t_next > now:
                    time.sleep((t_next - now) / 1e9)
                t0 = time.perf_counter_ns()
                command = fn((t_next - seg_start) / 1e9)
                error = 0
                try:
                    state = gripper.read_state()
                    t_read = time.perf_counter_ns()
                    goals = gripper.command_aperture(command)
                except Exception as exc:
                    error, state, goals, t_read = 1, None, {}, time.perf_counter_ns()
                    messages.append([len(rows), str(exc)])
                    if args.mark_led:
                        read_leds(f'after error at row {len(rows)}')
                t1 = time.perf_counter_ns()
                rows.append([
                    seg_index, round((t_next - t_begin) / 1e3, 1), round((t0 - t_begin) / 1e3, 1),
                    round((t_read - t0) / 1e3, 1), round((t1 - t_read) / 1e3, 1), round(command, 4),
                    goals.get(gripper.Finger1.id), goals.get(gripper.Finger2.id),
                    None if state is None else round(state['aperture'], 4),
                    None if state is None else state['position_left'],
                    None if state is None else state['position_right'],
                    None if state is None else state['load_raw_left'],
                    None if state is None else state['load_raw_right'],
                    None if state is None else int(state['moving']),
                    error,
                    None if state is None else state['voltage_left'],
                    None if state is None else state['voltage_right'],
                    None if state is None else state['temperature_left'],
                    None if state is None else state['temperature_right'],
                    None if state is None else state['hw_error_left'],
                    None if state is None else state['hw_error_right'],
                ])
                t_next += period_ns
                if t1 > t_next:
                    skip = (t1 - t_next) // period_ns + 1
                    missed += skip
                    t_next += skip * period_ns
        if args.mark_led:
            read_leds('end')
            for motor in motors:
                write_register(motor, ADDR_LED, 1, 0)
        out['results'] = {
            'columns': ['segment', 'scheduled_us', 'start_us', 'read_us', 'write_us', 'command_mm',
                        'goal_left', 'goal_right', 'aperture_mm', 'position_left', 'position_right',
                        'load_raw_left', 'load_raw_right', 'moving', 'error', 'voltage_left', 'voltage_right',
                        'temperature_left', 'temperature_right', 'hw_error_left', 'hw_error_right'],
            'rows': rows,
            'missed_periods': missed,
            'errors': sum(r[14] for r in rows),
            'error_messages': messages,
            'led_reads': led_reads,
        }
        return out
    finally:
        safe.restore()
        gripper.disconnect()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('info', 'bus', 'calls', 'loop', 'step', 'squeeze', 'track'))
    parser.add_argument('--port', default='/dev/ttyACM0')
    parser.add_argument('--baud', type=int, default=1_000_000)
    parser.add_argument('--ids', type=int, nargs=2, default=[1, 2], help='left (Finger1) and right (Finger2) ids')
    parser.add_argument('--out', required=True, help='JSON file to write (.gz to compress)')
    parser.add_argument('--label', default='', help='free text stored with the run (branch, settings)')
    parser.add_argument('--allow-motion', action='store_true',
                        help='allow torque enable, goal writes and finger motion')
    parser.add_argument('--blocking-reads', type=float, default=None, metavar='S',
                        help='set the serial read timeout to S seconds (the SDK default 0 polls)')
    parser.add_argument('--finger-angles', type=float, nargs=6, default=None,
                        metavar=('L_MIN', 'L_PAR', 'L_MAX', 'R_MIN', 'R_PAR', 'R_MAX'),
                        help='finger angles in degrees (Gripper finger1theta_* / finger2theta_*)')
    parser.add_argument('--speed', type=int, default=100, help='moving speed register during motion runs')
    parser.add_argument('--torque', type=int, default=200, help='torque limit register during motion runs')
    parser.add_argument('--n', type=int, default=2000, help='calls per measurement (bus, calls)')
    parser.add_argument('--moves', type=int, default=10, help='moves per set_goal_aperture variant (calls)')
    parser.add_argument('--move-base', type=float, default=60.0, help='aperture (mm) the calls moves start from')
    parser.add_argument('--move-steps', type=float, nargs='+', default=[1.0, 5.0], help='move sizes (mm)')
    parser.add_argument('--rate', type=float, default=100.0, help='loop and track rate (Hz)')
    parser.add_argument('--duration', type=float, default=60.0, help='loop duration (s)')
    parser.add_argument('--legacy', action='store_true', help='loop: the 10-read state sequence')
    parser.add_argument('--hold', action='store_true', help='loop: also SYNC_WRITE the starting positions')
    parser.add_argument('--step-speeds', type=int, nargs='+', default=[0, 100], help='step: moving speeds')
    parser.add_argument('--step-torques', type=int, nargs='+', default=[50, 100, 200, 400, 1023],
                        help='step: torque limits')
    parser.add_argument('--step-sizes', type=float, nargs='+', default=[2.0, 10.0, 30.0], help='step: crank degrees')
    parser.add_argument('--step-center', type=float, default=20.0, help='step: centre crank angle (deg)')
    parser.add_argument('--step-max-s', type=float, default=2.0, help='step: longest sampling per step (s)')
    parser.add_argument('--reps', type=int, default=3, help='step: repetitions per setting')
    parser.add_argument('--squeeze-torques', type=int, nargs='+', default=[100, 200, 400, 1023],
                        help='squeeze: torque limits')
    parser.add_argument('--squeeze-speed', type=int, default=100, help='squeeze: moving speed of the close')
    parser.add_argument('--squeeze-open-deg', type=float, default=10.0,
                        help='squeeze: crank angle (deg from parallel) each close starts from')
    parser.add_argument('--squeeze-s', type=float, default=3.0, help='squeeze: sampling after the close command (s)')
    parser.add_argument('--center', type=float, default=60.0, help='track: centre aperture (mm)')
    parser.add_argument('--amplitude', type=float, default=5.0, help='track: step half-height and sine amplitude (mm)')
    parser.add_argument('--steps', type=int, default=3, help='track: number of up/down step pairs')
    parser.add_argument('--step-hold', type=float, default=1.5, help='track: seconds per step level')
    parser.add_argument('--freqs', type=float, nargs='*', default=[0.5, 1.0, 2.0, 4.0], help='track: sine frequencies (Hz)')
    parser.add_argument('--sine-seconds', type=float, default=4.0, help='track: seconds per frequency')
    parser.add_argument('--min-cycles', type=int, default=3, help='track: at least this many periods')
    parser.add_argument('--mark-led', action='store_true',
                        help='track: turn the servo LEDs on and read them after each failed cycle and at the end '
                             '(a servo that restarted reads 0)')
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    handler = {'info': cmd_info, 'bus': cmd_bus, 'calls': cmd_calls, 'loop': cmd_loop,
               'step': cmd_step, 'squeeze': cmd_squeeze, 'track': cmd_track}
    out = handler[args.command](args)
    opener = gzip.open if args.out.endswith('.gz') else open
    with opener(args.out, 'wt') as f:
        json.dump(out, f)
    with open(args.out, 'rb+') as f:
        os.fsync(f.fileno())
    for key, value in out.get('results', {}).items():
        if isinstance(value, dict) and 'summary' in value:
            print(f"{key:36s} {value['summary']}  failures={value.get('failures', 0)} "
                  f"cpu_us/call={value.get('cpu_us_per_call', '')}")
        elif not isinstance(value, (list, dict)):
            print(f'{key:36s} {value}')
    print(f'wrote {args.out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
