"""tests/grasp_hold.py: its force controller on a simulated finger, and one run on the fake bus."""
import re

import grasp_hold
from test_ax12_streaming import NEW_GRIPPER_ANGLES, bus, earlier_goals, put_state  # noqa: F401


def contact(hold, stop, stiffness, ticks, start, refresh=13, dt=0.01):
    """True loads of a finger that follows its goal and stops at stop, at stiffness load units per
    servo unit of goal past the stop. Its load register takes a new value every refresh ticks."""
    position, goal, shown, loads, leads = start, float(start), 0, [], []
    for k in range(ticks):
        position = round(goal)
        load = 0
        if hold.close_sign * (position - stop) >= 0:
            position = stop
            load = min(1023, max(0, int(stiffness * hold.close_sign * (round(goal) - stop))))
        if k % refresh == 0:
            shown = load
        goal = hold.update(position, shown, k * dt)
        loads.append(load)
        leads.append(hold.close_sign * (goal - position))
    return loads, leads


def test_force_hold_approaches_then_settles_at_the_target_load():
    for close_sign, stiffness in ((+1, 32), (-1, 32), (+1, 20), (+1, 10)):
        hold = grasp_hold.ForceHold(300, close_sign)
        loads, leads = contact(hold, stop=500 + close_sign * 40, stiffness=stiffness, ticks=800,
                               start=500)
        assert hold.contact
        assert all(abs(load - 300) <= stiffness for load in loads[-100:])
        assert max(loads) <= 300 + stiffness and max(leads) <= hold.max_lead


def test_force_hold_steps_only_on_new_load_values():
    hold = grasp_hold.ForceHold(300, +1)
    hold.reset(500)
    hold.contact = True
    goals = [hold.update(500, 100, t) for t in (0.0, 0.01, 0.02, 0.05, 0.10)]
    assert goals == [504.0] * 5                         # one step of max_step for load 100
    assert hold.update(500, 100, 0.14) == 508.0         # 131 ms without a new value
    assert hold.update(500, 250, 0.15) == 509.0         # a new value: 0.02 * 50


def test_force_hold_backs_off_a_load_above_the_target():
    hold = grasp_hold.ForceHold(300, -1)
    hold.reset(600)
    hold.contact = True
    assert hold.update(600, 800, 0.0) == 600 + hold.max_step   # finger 2 opens toward larger units


def test_force_hold_stays_inside_the_finger_limits():
    hold = grasp_hold.ForceHold(300, +1, limits=(296, 573))
    hold.reset(570)
    goals = [hold.update(573, 0, 0.01 * k) for k in range(100)]
    assert max(goals) == 573 and not hold.contact


def test_grasp_hold_run_on_the_fake_bus(bus, capsys):
    gripper = grasp_hold.Gripper(servoport='fake-port', **NEW_GRIPPER_ANGLES)
    opened = earlier_goals(gripper, 60.0)
    bus.motion_step = 8
    bus.stops = {1: opened[1] + 20, 2: opened[2] - 20}
    bus.stiffness = 20
    bus.load_refresh_reads = 13
    put_state(bus, 1, 300)
    put_state(bus, 2, 700)
    bus.log.clear()
    angles = [str(NEW_GRIPPER_ANGLES[name]) for name in grasp_hold.ANGLE_NAMES]
    grasp_hold.main(['--port', 'fake-port', '--finger-angles', *angles, '--aperture', '60',
                     '--force', '4', '--duration', '2.0', '--rate', '200', '--no-prompt'])
    out = capsys.readouterr().out
    sync_writes = [entry[3] for entry in bus.log if entry[0] == 'sync_write']
    assert len(sync_writes) > 200 and 'overloads 0' in out
    pattern = r'mean \(sd\): left ([\d.]+) \([\d.]+\) N, right ([\d.]+)'
    forces = re.search(pattern, out).groups()
    assert all(abs(float(force) - 4.0) < 0.4 for force in forces), out
    released = [1, opened[1] & 0xFF, opened[1] >> 8, 2, opened[2] & 0xFF, opened[2] >> 8]
    assert sync_writes[-1] == released
