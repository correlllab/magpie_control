#!/usr/bin/env python3
"""Call a running gripper node's services in the order and with the timeouts of GOLEM's golem_skills.

The sequence of golem_skills/base.py (correlllab/GOLEM d786846): set_position 106 mm at speed 1.0
(open_gripper), set_force 15 N and close (close_gripper), a settle of 1 s, then grip-hold ticks at
5 Hz, each a reset_overload and a close with a timeout of 0.15 s, and finally set_position 50 mm
and 106 mm at speed 1.0. Every call's duration and result and every gripper/state message are
stored; the summary is printed and written as JSON.

    python3 golem_sequence.py --ticks 25 --out golem_sequence.json
"""
import argparse
import json
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger
from magpie_msgs.msg import GripperState
from magpie_msgs.srv import SetGripperForce, SetGripperPosition

HOLD_TIMEOUT_S = 0.15
SERVICE_TIMEOUT_S = 30.0


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--ns', default='', help='namespace of the gripper node, e.g. /left')
    parser.add_argument('--ticks', type=int, default=25, help='grip-hold ticks at 5 Hz')
    parser.add_argument('--force', type=float, default=15.0, help="set_force request in N (GOLEM's is 15 N)")
    parser.add_argument('--out', default='golem_sequence.json')
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node('golem_sequence', namespace=args.ns or None)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    states = []
    node.create_subscription(GripperState, 'gripper/state',
                             lambda m: states.append((time.monotonic(), m.position, m.force, m.temperature,
                                                      list(m.finger_positions))), 10)
    clients = {
        'set_position': node.create_client(SetGripperPosition, 'gripper/set_position'),
        'set_force': node.create_client(SetGripperForce, 'gripper/set_force'),
        'close': node.create_client(Trigger, 'gripper/close'),
        'reset_overload': node.create_client(Trigger, 'gripper/reset_overload'),
    }
    for name, client in clients.items():
        if not client.wait_for_service(timeout_sec=10.0):
            raise SystemExit(f'gripper/{name} is not available')
    calls = []

    def call(name, request, timeout):
        start = time.monotonic()
        future = clients[name].call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        done.wait(timeout)
        seconds = time.monotonic() - start
        result = future.result() if future.done() else None
        entry = {'name': name, 't': start, 'seconds': seconds, 'in_time': result is not None,
                 'success': bool(result and result.success),
                 'message': result.message if result else 'no response'}
        if isinstance(request, SetGripperPosition.Request):
            entry['position'] = request.position
            entry['actual_position'] = result.actual_position if result else None
        calls.append(entry)
        return result

    def position(mm):
        return call('set_position', SetGripperPosition.Request(position=mm, speed=1.0), SERVICE_TIMEOUT_S)

    wait_end = time.monotonic() + 3.0  # a state message before the first call records where the fingers start
    while not states and time.monotonic() < wait_end:
        time.sleep(0.02)
    t0 = time.monotonic()
    position(106.0)
    time.sleep(1.0)
    call('set_force', SetGripperForce.Request(max_force=args.force), SERVICE_TIMEOUT_S)
    call('close', Trigger.Request(), SERVICE_TIMEOUT_S)
    time.sleep(1.0)
    next_tick = time.monotonic()
    for _ in range(args.ticks):
        call('reset_overload', Trigger.Request(), HOLD_TIMEOUT_S)
        call('close', Trigger.Request(), HOLD_TIMEOUT_S)
        next_tick += 0.2
        time.sleep(max(0.0, next_tick - time.monotonic()))
    position(50.0)
    position(106.0)
    time.sleep(0.5)

    def stats(name):
        s = sorted(c['seconds'] * 1e3 for c in calls if c['name'] == name)
        return {'n': len(s), 'median_ms': s[len(s) // 2], 'max_ms': s[-1],
                'failed': sum(not c['success'] for c in calls if c['name'] == name)}

    span = [s[0] for s in states if s[0] >= t0]
    before = [s[1:] for s in states if s[0] < t0]
    summary = {
        'force_request_n': args.force,
        'start_aperture_mm': round(before[-1][0], 2) if before else None,
        'start_finger_positions_mm': [round(x, 2) for x in before[-1][3]] if before else None,
        'calls': {name: stats(name) for name in ('set_position', 'set_force', 'close', 'reset_overload')},
        'hold_calls_over_0_15_s': sum(not c['in_time'] for c in calls if c['name'] in ('reset_overload', 'close')),
        'set_position': [(c['position'], round(c['actual_position'], 2), round(c['seconds'] * 1e3, 1))
                         for c in calls if c['name'] == 'set_position'],
        'state_messages': len(span),
        'state_rate_hz': (len(span) - 1) / (span[-1] - span[0]) if len(span) > 1 else 0.0,
    }
    print(json.dumps(summary, indent=1))
    # 'states' are timed from t0, the start of the first call; 'calls' keep time.monotonic()
    json.dump({'summary': summary, 'calls': calls, 't0': t0,
               'states': [(s[0] - t0,) + tuple(s[1:]) for s in states]}, open(args.out, 'w'))
    executor.shutdown()
    spinner.join(timeout=2.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
