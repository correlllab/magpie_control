#!/usr/bin/env python3
"""Hold a grasp at a set force with the MAGPIE gripper, in a closed loop on the AX-12 load.

The fingers first go to --aperture (mm, the distance between them). After Enter, or at once with
--no-prompt, each finger closes until its present load reaches the load that Gripper.N_to_load
gives for --force, and the loop keeps it there at --rate Hz until --duration s have passed or
Ctrl-C. The fingers then go back to --aperture. --force is the force of one finger in N, the
quantity that Gripper.load_to_N gives and /gripper/state reports as force.

Each tick is one read_state() (one READ per servo) and one command_positions() (one SYNC_WRITE).
Before contact each finger's goal advances --approach-step servo units per tick. After contact
the goal moves only when the servo's load register shows a new value, about every 131 ms: by
--gain servo units per unit of load below the target, at most --max-step units (ForceHold). The
servo's position loop turns the goal's lead over the finger into torque. The torque limit, by
default 1.5 times the target load plus 50, caps the force if the loop overshoots. A servo that
reports an overload gets its torque limit written again, and its goal restarts from the finger.

With --viewer a second process plots the force, the aperture and the loop rate as they arrive.

    python3 tests/grasp_hold.py --port /dev/ttyACM0 \\
        --finger-angles 86.6 148.4 168.3 129.4 145.2 211.4 --aperture 60 --force 4 --viewer
"""
import argparse
import csv
import multiprocessing as mp
import queue
import signal
import statistics
import sys
import time
import types

# gripper.py imports the eFlesh/AnySkin driver at module level; this script does not use it.
try:
    import anyskin  # noqa: F401
except ModuleNotFoundError:
    sys.modules['anyskin'] = types.SimpleNamespace(AnySkinProcess=object)

from magpie_control.ax12 import Ax12CommError  # noqa: E402
from magpie_control.gripper import Gripper  # noqa: E402

ANGLE_NAMES = ('finger1theta_min', 'finger1theta_90', 'finger1theta_max',
               'finger2theta_min', 'finger2theta_90', 'finger2theta_max')
OVERLOAD_BIT = 0x20
LOAD_MAGNITUDE = 0x3FF   # bits 0-9 of the present load; bit 10 is its direction


def _interrupt(signum, frame):
    raise KeyboardInterrupt


class ForceHold:
    """Force control of one finger through its goal position.

    Before contact the goal advances approach_step servo units per tick. Contact is a finger that
    lags its goal by contact_lead units, or a load above half the target. After contact the goal
    moves only when a new load value arrives, because the AX-12's present load changes only about
    every 131 ms (Section 4 of docs/experiments/20261203-ax12_bandwidth). A load value that has not
    changed for load_period_s counts as a new value. Each new value moves the goal toward closing
    by gain servo units per unit of load below the target, at most max_step units; a load above the
    target moves it back. The goal stays within max_lead units of the finger and inside limits.
    """

    def __init__(self, target_load, close_sign, gain=0.02, max_step=4.0, approach_step=0.5,
                 contact_lead=5.0, max_lead=40.0, load_period_s=0.131, limits=(0, 1023)):
        self.target_load = float(target_load)
        self.close_sign = close_sign   # +1 when the finger closes toward larger servo units
        self.gain = gain
        self.max_step = max_step
        self.approach_step = approach_step
        self.contact_lead = contact_lead
        self.max_lead = max_lead
        self.load_period_s = load_period_s
        self.limits = limits
        self.goal = None
        self.contact = False
        self.last_load = None
        self.last_step_t = None
        self.load_steps = 0

    def reset(self, position):
        self.goal = float(position)
        self.contact = False
        self.last_load = None
        self.last_step_t = None

    def update(self, position, load, now):
        """New goal (servo units, float) from the present position, load magnitude and time (s)."""
        if self.goal is None:
            self.reset(position)
        if not self.contact:
            lead = self.close_sign * (self.goal - position)
            if lead >= self.contact_lead or load >= 0.5 * self.target_load:
                self.contact = True
            else:
                self.goal += self.close_sign * self.approach_step
        if self.contact and (load != self.last_load or self.last_step_t is None
                             or now - self.last_step_t >= self.load_period_s):
            step = min(self.max_step, max(-self.max_step, self.gain * (self.target_load - load)))
            self.goal += self.close_sign * step
            self.last_load, self.last_step_t = load, now
            self.load_steps += 1
        lead = min(self.max_lead, max(-self.max_lead, self.close_sign * (self.goal - position)))
        self.goal = min(self.limits[1], max(self.limits[0], position + self.close_sign * lead))
        return self.goal


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--port', default='/dev/ttyACM0')
    parser.add_argument('--finger-angles', type=float, nargs=6, metavar='DEG', required=True,
                        help='the gripper calibration, in the order ' + ' '.join(ANGLE_NAMES))
    parser.add_argument('--aperture', type=float, required=True,
                        help='opening before the grasp and after it, mm between the fingers')
    parser.add_argument('--force', type=float, required=True,
                        help='target force of each finger, N (Gripper.N_to_load converts it)')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='seconds to hold; 0 holds until Ctrl-C')
    parser.add_argument('--rate', type=float, default=100.0, help='control rate, Hz')
    parser.add_argument('--speed', type=int, default=0,
                        help='AX-12 moving speed; 0 is no speed limit')
    parser.add_argument('--torque-limit', type=int, default=None,
                        help='AX-12 torque limit (0-1023); default 1.5 x target load + 50')
    parser.add_argument('--gain', type=float, default=0.02,
                        help='goal step per new load value per unit of load error, servo units')
    parser.add_argument('--max-step', type=float, default=4.0,
                        help='largest goal step per new load value, servo units')
    parser.add_argument('--approach-step', type=float, default=0.5,
                        help='goal step per tick before contact, servo units')
    parser.add_argument('--contact-lead', type=float, default=5.0,
                        help='lag of the finger behind its goal that counts as contact (units)')
    parser.add_argument('--max-lead', type=float, default=40.0,
                        help='largest distance of the goal past the finger, servo units')
    parser.add_argument('--no-prompt', action='store_true',
                        help='grasp at once instead of waiting for Enter')
    parser.add_argument('--viewer', action='store_true',
                        help='plot force, aperture and loop rate live in a second process')
    parser.add_argument('--window', type=float, default=20.0, help='seconds shown by the viewer')
    parser.add_argument('--log', default=None, help='write every tick to this CSV file')
    args = parser.parse_args(argv)
    if args.force <= 0 or args.rate <= 0:
        parser.error('--force and --rate must be positive')
    return args


def viewer(samples, target_force, rate_hz, window_s):
    """Plot the samples (t, force_left, force_right, aperture, aperture_goal, rate_hz) live."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)   # Ctrl-C stops the control loop, which ends this
    import collections

    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    data = collections.deque()
    fig, (ax_force, ax_aperture, ax_rate) = plt.subplots(3, 1, sharex=True, figsize=(9, 8))
    fig.canvas.manager.set_window_title('grasp_hold')
    title = fig.suptitle(f'target {target_force:.2f} N per finger, {rate_hz:.0f} Hz')
    ax_force.axhline(target_force, color='black', linestyle='--', linewidth=1, label='target')
    (force_left,) = ax_force.plot([], [], color='#2a6fb0', linewidth=1.5, label='left finger')
    (force_right,) = ax_force.plot([], [], color='#c8553d', linewidth=1.5, label='right finger')
    ax_force.set_ylabel('force (N)')
    ax_force.legend(loc='lower right', frameon=False)
    (aperture,) = ax_aperture.plot([], [], color='black', linewidth=1.5, label='measured')
    (aperture_goal,) = ax_aperture.plot([], [], color='#7a7a7a', linewidth=1, linestyle='--',
                                        label='goal')
    ax_aperture.set_ylabel('aperture (mm)')
    ax_aperture.legend(loc='upper left', frameon=False)
    (rate,) = ax_rate.plot([], [], color='black', linewidth=1)
    ax_rate.set_ylabel('loop rate (Hz)')
    ax_rate.set_xlabel('time (s)')
    for ax in (ax_force, ax_aperture, ax_rate):
        ax.grid(True, color='#e0e0e0', linewidth=0.5)
    ended = [False]

    def update(_frame):
        while True:
            try:
                item = samples.get_nowait()
            except queue.Empty:
                break
            if item is None:
                ended[0] = True
                break
            data.append(item)
        while len(data) > 1 and data[-1][0] - data[0][0] > window_s:
            data.popleft()
        if data:
            columns = list(zip(*data))
            for line, values in zip((force_left, force_right, aperture, aperture_goal, rate),
                                    columns[1:]):
                line.set_data(columns[0], values)
            ax_aperture.relim()
            ax_aperture.autoscale_view(scalex=False)
            ax_force.set_ylim(0, 1.15 * max(1.2 * target_force, max(columns[1]), max(columns[2])))
            ax_rate.set_ylim(0, 1.15 * max(1.2 * rate_hz, max(columns[5])))
            ax_force.set_xlim(max(0.0, columns[0][-1] - window_s), max(window_s, columns[0][-1]))
        if ended[0]:
            title.set_text('the control loop has ended; close this window')
        return force_left, force_right, aperture, aperture_goal, rate

    animation = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
    fig.tight_layout()
    plt.show()
    del animation


def main(argv=None):
    args = parse_args(argv)

    samples, view = None, None
    if args.viewer:   # before the port opens, so the plotting process holds no copy of it
        samples = mp.Queue()
        samples.cancel_join_thread()
        view = mp.Process(target=viewer, args=(samples, args.force, args.rate, args.window),
                          daemon=True)
        view.start()

    gripper = Gripper(servoport=args.port, **dict(zip(ANGLE_NAMES, args.finger_angles)))
    target_load = gripper.N_to_load(args.force)
    if not 0 < target_load < 1016:
        raise SystemExit(f'--force {args.force} N is outside the calibration, '
                         '0 to 16.1 N per finger')
    torque_limit = args.torque_limit
    if torque_limit is None:
        torque_limit = min(1023, int(1.5 * target_load) + 50)
    gripper.set_speed(args.speed)
    gripper.set_torque(torque_limit)
    gripper.Finger1.enable_torque()
    gripper.Finger2.enable_torque()
    print(f'target {args.force:.2f} N per finger = load {target_load:.0f}; '
          f'torque limit {torque_limit}, speed {args.speed}, {args.rate:.0f} Hz', flush=True)

    log_file, log = None, None
    if args.log:
        log_file = open(args.log, 'w', newline='')
        log = csv.writer(log_file)
        log.writerow(['t_s', 'position_left', 'position_right', 'goal_left', 'goal_right',
                      'load_raw_left', 'load_raw_right', 'force_left_n', 'force_right_n',
                      'aperture_mm', 'hw_error_left', 'hw_error_right', 'bus_ms'])

    period = 1.0 / args.rate
    holds = tuple(ForceHold(target_load, sign, gain=args.gain, max_step=args.max_step,
                            approach_step=args.approach_step, contact_lead=args.contact_lead,
                            max_lead=args.max_lead, limits=gripper.goal_position_limits(finger))
                  for sign, finger in ((+1, 'left'), (-1, 'right')))
    ticks, late, overloads, comm_errors, consecutive_errors = 0, 0, 0, 0, 0
    forces, bus_ms, tick_times = [], [], []
    t_contact = None
    try:
        state = gripper.set_goal_aperture(args.aperture, record_load=False)
        print(f"at {state['aperture']:.1f} mm", flush=True)
        if not args.no_prompt:
            input('Put the object between the fingers and press Enter to grasp (Ctrl-C ends) ')
        holds[0].reset(state['position_left'])
        holds[1].reset(state['position_right'])
        t0 = time.perf_counter()
        next_tick = t0
        last_print = t0
        while args.duration <= 0 or time.perf_counter() - t0 < args.duration:
            tick_start = time.perf_counter()
            try:
                state = gripper.read_state()
            except Ax12CommError as e:
                comm_errors += 1
                consecutive_errors += 1
                if consecutive_errors >= 20:
                    raise RuntimeError(f'20 reads in a row failed: {e}') from e
                next_tick += period
                time.sleep(max(0.0, next_tick - time.perf_counter()))
                continue
            consecutive_errors = 0
            if (state['hw_error_left'] | state['hw_error_right']) & OVERLOAD_BIT:
                overloads += 1
                gripper.set_torque(torque_limit)
                holds[0].reset(state['position_left'])
                holds[1].reset(state['position_right'])
            load_left = state['load_raw_left'] & LOAD_MAGNITUDE
            load_right = state['load_raw_right'] & LOAD_MAGNITUDE
            goal_left = holds[0].update(state['position_left'], load_left, tick_start)
            goal_right = holds[1].update(state['position_right'], load_right, tick_start)
            sent = gripper.command_positions(left=goal_left, right=goal_right)
            tick_end = time.perf_counter()

            t = tick_start - t0
            ticks += 1
            tick_times.append(tick_start)
            bus_ms.append(1e3 * (tick_end - tick_start))
            force_left = gripper.load_to_N(load_left)
            force_right = gripper.load_to_N(load_right)
            forces.append((t, force_left, force_right))
            if t_contact is None and min(force_left, force_right) >= 0.8 * args.force:
                t_contact = t
            goal_aperture = (gripper.theta_to_aperture(gripper.position_to_theta(
                sent[gripper.Finger1.id], finger='left')) + gripper.theta_to_aperture(
                gripper.position_to_theta(sent[gripper.Finger2.id], finger='right')))
            recent = tick_times[-26:]
            rate_hz = (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) > 1 else 0.0
            if samples is not None:
                samples.put((t, force_left, force_right, state['aperture'], goal_aperture,
                             rate_hz))
            if log is not None:
                log.writerow([f'{t:.4f}', state['position_left'], state['position_right'],
                              f'{goal_left:.2f}', f'{goal_right:.2f}', state['load_raw_left'],
                              state['load_raw_right'], f'{force_left:.3f}', f'{force_right:.3f}',
                              f"{state['aperture']:.2f}", state['hw_error_left'],
                              state['hw_error_right'], f'{bus_ms[-1]:.3f}'])
            if tick_end - last_print >= 1.0:
                last_print = tick_end
                print(f't {t:5.1f} s  force {force_left:5.2f} {force_right:5.2f} N  '
                      f"aperture {state['aperture']:5.1f} mm  {rate_hz:5.1f} Hz  "
                      f'overloads {overloads}', flush=True)

            next_tick += period
            delay = next_tick - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                late += 1
                if delay < -period:
                    next_tick = time.perf_counter()   # far behind: start the schedule again
    except KeyboardInterrupt:
        print('\nstopped', flush=True)
    finally:
        try:
            gripper.set_goal_aperture(args.aperture, record_load=False)
            print(f'released to {args.aperture:.1f} mm', flush=True)
        except Exception as e:   # keep the summary and the viewer shutdown below
            print(f'release failed: {e}', file=sys.stderr, flush=True)
        if log_file is not None:
            log_file.close()
        if samples is not None:
            samples.put(None)

    if ticks > 1:
        elapsed = tick_times[-1] - tick_times[0]
        print(f'{ticks} ticks in {elapsed:.2f} s ({(ticks - 1) / elapsed:.1f} Hz); '
              f'late ticks {late}; bus time per tick median {statistics.median(bus_ms):.2f} ms, '
              f'max {max(bus_ms):.2f} ms')
        held = [f for f in forces if f[0] >= forces[-1][0] / 2.0]
        left, right = [f[1] for f in held], [f[2] for f in held]
        print(f'force over the second half, mean (sd): '
              f'left {statistics.mean(left):.2f} ({statistics.pstdev(left):.2f}) N, '
              f'right {statistics.mean(right):.2f} ({statistics.pstdev(right):.2f}) N; '
              f'target {args.force:.2f} N')
        contact = 'never' if t_contact is None else f'{t_contact:.2f} s'
        print(f'both fingers at 80 % of the target: {contact}; overloads {overloads}; '
              f'failed reads {comm_errors}')
        print(f'goal steps on new load values: left {holds[0].load_steps}, '
              f'right {holds[1].load_steps}, in {elapsed:.2f} s')
    if view is not None and view.is_alive():
        print('close the plot window to exit', flush=True)
        view.join()


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, _interrupt)   # a kill also releases the object
    main()
