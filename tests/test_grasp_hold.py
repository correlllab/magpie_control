"""tests/grasp_hold.py: its force controller on a simulated finger, and one run on the fake bus."""
import re

import grasp_hold
from test_ax12_streaming import NEW_GRIPPER_ANGLES, bus, earlier_goals, put_state  # noqa: F401


def contact(hold, stop, stiffness, ticks, start, follow=8):
    """Loads of a finger that moves up to follow units per tick toward its goal and stops at stop."""
    position, goal, loads, leads = start, float(start), [], []
    for _ in range(ticks):
        position += max(-follow, min(follow, round(goal) - position))
        load = 0
        if hold.close_sign * (position - stop) >= 0:
            position = stop
            load = min(1023, max(0, int(stiffness * hold.close_sign * (round(goal) - stop))))
        goal = hold.update(position, load)
        loads.append(load)
        leads.append(hold.close_sign * (goal - position))
    return loads, leads


def test_force_hold_closes_and_settles_at_the_target_load():
    for close_sign, stiffness in ((+1, 32), (-1, 32), (+1, 10), (+1, 150)):
        hold = grasp_hold.ForceHold(300, close_sign)
        loads, leads = contact(hold, stop=500 + close_sign * 60, stiffness=stiffness, ticks=400,
                               start=500)
        assert all(abs(load - 300) <= stiffness for load in loads[-50:])
        assert max(loads) <= 300 + stiffness and max(leads) <= hold.max_lead


def test_force_hold_backs_off_a_load_above_the_target():
    hold = grasp_hold.ForceHold(300, -1)
    hold.reset(600)
    assert hold.update(600, 800) == 600 + hold.max_step   # finger 2 opens toward larger units


def test_force_hold_keeps_the_goal_near_a_finger_that_does_not_move():
    hold = grasp_hold.ForceHold(300, +1)
    for _ in range(100):
        goal = hold.update(450, 0)
    assert goal == 450 + hold.max_lead


def test_grasp_hold_run_on_the_fake_bus(bus, capsys):
    bus.motion_step = 8
    bus.stops = {1: 440, 2: 600}
    bus.stiffness = 20
    put_state(bus, 1, 300)
    put_state(bus, 2, 700)
    angles = [str(NEW_GRIPPER_ANGLES[name]) for name in grasp_hold.ANGLE_NAMES]
    grasp_hold.main(['--port', 'fake-port', '--finger-angles', *angles, '--aperture', '60',
                     '--force', '4', '--duration', '1.0', '--rate', '200', '--no-prompt'])
    out = capsys.readouterr().out
    sync_writes = [entry[3] for entry in bus.log if entry[0] == 'sync_write']
    assert len(sync_writes) > 100 and 'overloads 0' in out
    forces = re.search(r'mean \(sd\): left ([\d.]+) \([\d.]+\) N, right ([\d.]+)', out).groups()
    assert all(abs(float(force) - 4.0) < 0.3 for force in forces)
    goals = earlier_goals(grasp_hold.Gripper(servoport='fake-port', **NEW_GRIPPER_ANGLES), 60.0)
    assert sync_writes[-1] == [1, goals[1] & 0xFF, goals[1] >> 8, 2, goals[2] & 0xFF, goals[2] >> 8]
