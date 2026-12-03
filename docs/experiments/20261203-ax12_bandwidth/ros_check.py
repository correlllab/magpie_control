#!/usr/bin/env python3
"""ROS checks of gripper_node for 20261203-ax12_control_bandwidth.html.

Start gripper_node first, in the same ROS_DOMAIN_ID, then:

    python3 ros_check.py --out ros.json.gz [--service] [--stream]

idle     records gripper/state arrivals for --idle-s seconds.
service  calls gripper/set_position --calls times, alternating --apertures, and times each round trip.
stream   publishes centre + amplitude * sin(2 pi f t) on gripper/command_aperture at --rate Hz for each
         frequency in --freqs (only a node with that topic moves), recording gripper/state meanwhile.
"""
import argparse
import gzip
import json
import math
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float64

from magpie_msgs.msg import GripperState
from magpie_msgs.srv import SetGripperPosition


class Check(Node):
    def __init__(self):
        super().__init__('ax12_bandwidth_check')
        self.rows = []
        self.create_subscription(GripperState, 'gripper/state', self.on_state, 100)
        self.publisher = self.create_publisher(Float64, 'gripper/command_aperture', 10)
        self.client = self.create_client(SetGripperPosition, 'gripper/set_position')

    def on_state(self, msg):
        self.rows.append([time.perf_counter_ns() // 1000, round(msg.position, 4), round(msg.force, 4),
                          int(msg.is_moving), [round(x, 4) for x in msg.finger_positions]])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--out', required=True)
    parser.add_argument('--label', default='')
    parser.add_argument('--idle-s', type=float, default=30.0)
    parser.add_argument('--service', action='store_true')
    parser.add_argument('--calls', type=int, default=10)
    parser.add_argument('--apertures', type=float, nargs=2, default=[55.0, 60.0])
    parser.add_argument('--stream', action='store_true')
    parser.add_argument('--rate', type=float, default=100.0)
    parser.add_argument('--center', type=float, default=60.0)
    parser.add_argument('--amplitude', type=float, default=5.0)
    parser.add_argument('--freqs', type=float, nargs='+', default=[0.5, 1.0, 2.0])
    parser.add_argument('--seconds-per-freq', type=float, default=6.0)
    parser.add_argument('--single-threaded', action='store_true', help='spin a SingleThreadedExecutor')
    parser.add_argument('--threads', type=int, default=2, help='threads of the MultiThreadedExecutor')
    args = parser.parse_args()

    rclpy.init()
    node = Check()
    executor = SingleThreadedExecutor() if args.single_threaded else MultiThreadedExecutor(num_threads=args.threads)
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    out = {'meta': {'label': args.label, 'started': time.strftime('%Y-%m-%dT%H:%M:%S%z'), 'args': vars(args)},
           'phases': {}}

    time.sleep(2.0)
    t0 = time.perf_counter_ns() // 1000
    time.sleep(args.idle_s)
    out['phases']['idle'] = [t0, time.perf_counter_ns() // 1000]

    if args.service:
        if not node.client.wait_for_service(timeout_sec=5.0):
            raise SystemExit('gripper/set_position is not available')
        calls = []
        t0 = time.perf_counter_ns() // 1000
        for i in range(args.calls):
            target = args.apertures[i % 2]
            request = SetGripperPosition.Request()
            request.position = target
            request.speed = 0.0
            ts = time.perf_counter_ns()
            future = node.client.call_async(request)
            while not future.done():
                time.sleep(0.0005)
            te = time.perf_counter_ns()
            response = future.result()
            calls.append({'target_mm': target, 'round_trip_us': (te - ts) // 1000,
                          'actual_mm': round(response.actual_position, 4), 'success': bool(response.success)})
            time.sleep(0.3)
        out['phases']['service'] = [t0, time.perf_counter_ns() // 1000]
        out['service_calls'] = calls

    if args.stream:
        published = []
        period = 1.0 / args.rate
        t0 = time.perf_counter_ns() // 1000
        for f in [None] + list(args.freqs):
            duration = 1.5 if f is None else max(3.0 / f, args.seconds_per_freq)
            start = time.perf_counter()
            k = 0
            while True:
                t_next = start + k * period
                if t_next - start >= duration:
                    break
                delay = t_next - time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
                t = t_next - start
                value = args.center if f is None else args.center + args.amplitude * math.sin(2 * math.pi * f * t)
                node.publisher.publish(Float64(data=value))
                published.append([time.perf_counter_ns() // 1000, 0.0 if f is None else f, round(value, 4)])
                k += 1
        out['phases']['stream'] = [t0, time.perf_counter_ns() // 1000]
        out['published'] = published

    time.sleep(0.5)
    out['state_rows'] = node.rows
    executor.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
    opener = gzip.open if args.out.endswith('.gz') else open
    with opener(args.out, 'wt') as fh:
        json.dump(out, fh)
    idle = [r[0] for r in node.rows if out['phases']['idle'][0] <= r[0] <= out['phases']['idle'][1]]
    if len(idle) > 1:
        print(f'idle: {len(idle)} state messages in {(idle[-1] - idle[0]) / 1e6:.2f} s, '
              f'{(len(idle) - 1) / ((idle[-1] - idle[0]) / 1e6):.2f} Hz')
    for call in out.get('service_calls', []):
        print('service', call)
    print(f'wrote {args.out}')


if __name__ == '__main__':
    main()
