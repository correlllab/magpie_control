"""gripper_node's choice of finger angles between the board's calibration table and the launch file.

GripperNode starts over the simulated bus of test_ax12_streaming.py, with read_calibration replaced
by a stub that returns a stored table, None (no table, as with the stock bridge firmware) or an
error. The angles of the two grippers of GOLEM's H1-2 (h12_grippers.launch.py) stand for a gripper
and the one it can be swapped with. Needs ROS 2 Humble and magpie_msgs, as test_gripper_node.py:

    python3 -m pytest tests/test_node_calibration.py -p no:launch_testing -p no:launch_ros
"""
import os
import uuid

import pytest

os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_DOMAIN_ID'] = os.environ.get('MAGPIE_TEST_ROS_DOMAIN_ID', '97')

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('magpie_msgs')

# test_ax12_streaming stubs the eFlesh driver that gripper.py imports.
from test_ax12_streaming import FakePacketHandler, FakePort  # noqa: E402
from magpie_control.ax12 import Ax12  # noqa: E402
from magpie_control import gripper_node as gripper_node_module  # noqa: E402
from magpie_control.board_calibration import (  # noqa: E402
    ANGLE_NAMES, BoardCalibration, BoardCalibrationError)

# correlllab/GOLEM d786846, core_ws/src/golem_bringup/launch/h12/h12_grippers.launch.py
H12_LEFT = dict(finger1theta_min=87.98, finger1theta_90=144.37, finger1theta_max=170.97,
                finger2theta_min=136.01, finger2theta_90=162.91, finger2theta_max=211.73)
H12_RIGHT = dict(finger1theta_min=86.51, finger1theta_90=142.31, finger1theta_max=168.91,
                 finger2theta_min=131.67, finger2theta_90=158.57, finger2theta_max=210.26)


class RecordingLogger:
    def __init__(self):
        self.records = []

    def _log(self, level, message):
        self.records.append((level, message))

    def debug(self, message, **kwargs):
        self._log('debug', message)

    def info(self, message, **kwargs):
        self._log('info', message)

    def warning(self, message, **kwargs):
        self._log('warning', message)

    warn = warning

    def error(self, message, **kwargs):
        self._log('error', message)

    def fatal(self, message, **kwargs):
        self._log('fatal', message)

    def at(self, level):
        return [message for found, message in self.records if found == level]


def stored(angles, label='h12 left'):
    return BoardCalibration(angles=dict(angles), finger_ids=(1, 2), label=label)


def in_use(node):
    return {n: getattr(node.gripper, n[0].upper() + n[1:]) for n in ANGLE_NAMES}


def parameters(node):
    return {n: node.get_parameter(n).value for n in ANGLE_NAMES}


@pytest.fixture
def start_node(monkeypatch):
    bus = FakePacketHandler()

    def fake_connect(cls):
        cls.portHandler = FakePort()
        cls.packetHandler = bus
        cls.CONNECTED = True

    monkeypatch.setattr(Ax12, 'connect', classmethod(fake_connect))
    nodes = []

    def start(table, angles=None, **params):
        """table: what read_calibration gives, a BoardCalibration or None, or an exception it raises."""
        reads = []

        def fake_read_calibration(port_handler, packet_handler, board_id=200):
            reads.append(board_id)
            if isinstance(table, Exception):
                raise table
            return table

        monkeypatch.setattr(gripper_node_module, 'read_calibration', fake_read_calibration)
        logger = RecordingLogger()
        monkeypatch.setattr(gripper_node_module.GripperNode, 'get_logger', lambda self: logger)
        args = ['--ros-args', '-r', f'__ns:=/test_{uuid.uuid4().hex[:8]}',
                '-p', 'auto_detect_port:=false', '-p', 'port:=fake-port']
        for name, value in {**(angles or {}), **params}.items():
            args += ['-p', f'{name}:={str(value).lower() if isinstance(value, bool) else value}']
        rclpy.init(args=args)
        nodes.append(gripper_node_module.GripperNode())
        return nodes[-1], logger, reads

    yield start
    for node in nodes:
        node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def test_launch_angles_that_agree_with_the_board_are_confirmed(start_node):
    node, log, reads = start_node(stored(H12_LEFT), angles=H12_LEFT)
    assert reads == [200]
    assert in_use(node) == parameters(node) == H12_LEFT
    assert log.at('error') == []
    assert 'Finger angles of the launch parameters agree with the board within 0.5 deg' in log.at('info')


def test_another_grippers_launch_angles_give_an_error_and_the_board_angles_are_used(start_node):
    node, log, _ = start_node(stored(H12_LEFT), angles=H12_RIGHT)
    assert in_use(node) == parameters(node) == H12_LEFT
    [error] = log.at('error')
    assert "of the board (label 'h12 left') differ by more than 0.5 deg" in error
    for name in ANGLE_NAMES:   # the two grippers differ by 1.47 to 4.34 deg in every angle
        assert f'{name} {H12_LEFT[name]:.2f} on the board, {H12_RIGHT[name]:.2f} in the parameters' in error
    assert 'stored for the other' not in error


def test_launch_angles_with_the_fingers_exchanged_are_named_as_such(start_node):
    def other_finger(name):
        return (name.replace('finger1', 'finger2') if name.startswith('finger1')
                else name.replace('finger2', 'finger1'))

    exchanged = {other_finger(n): v for n, v in H12_LEFT.items()}
    assert exchanged['finger1theta_min'] == H12_LEFT['finger2theta_min']
    node, log, _ = start_node(stored(H12_LEFT), angles=exchanged)
    assert in_use(node) == H12_LEFT
    [error] = log.at('error')
    assert 'The launch parameters give each finger the angles stored for the other.' in error


def test_a_difference_within_the_tolerance_is_not_an_error(start_node):
    near = dict(H12_LEFT, finger2theta_max=H12_LEFT['finger2theta_max'] + 0.4)
    node, log, _ = start_node(stored(H12_LEFT), angles=near)
    assert log.at('error') == [] and in_use(node) == H12_LEFT


def test_the_tolerance_is_a_parameter(start_node):
    near = dict(H12_LEFT, finger2theta_max=H12_LEFT['finger2theta_max'] + 0.4)
    _, log, _ = start_node(stored(H12_LEFT), angles=near, calibration_tolerance_deg=0.1)
    [error] = log.at('error')
    assert 'finger2theta_max 211.73 on the board, 212.13 in the parameters' in error


def test_board_angles_replace_the_defaults_without_a_comparison(start_node):
    node, log, _ = start_node(stored(H12_LEFT))
    assert in_use(node) == parameters(node) == H12_LEFT
    assert log.at('error') == [] and not [m for m in log.at('info') if 'agree' in m]


def test_launch_angles_are_kept_when_the_board_stores_none(start_node):
    node, log, _ = start_node(None, angles=H12_RIGHT)
    assert in_use(node) == parameters(node) == H12_RIGHT
    assert log.at('error') == [] and log.at('warning') == []
    assert ('No calibration stored on the board at ID 200; finger angles from the launch parameters'
            in log.at('info'))


def test_launch_angles_are_kept_when_the_table_read_fails(start_node):
    failure = BoardCalibrationError('read of the calibration table at ID 200: result -3001')
    node, log, _ = start_node(failure, angles=H12_RIGHT)
    assert in_use(node) == parameters(node) == H12_RIGHT
    [error] = log.at('error')
    assert error.endswith('not read (read of the calibration table at ID 200: result -3001); '
                          'finger angles from the launch parameters')


def test_the_board_is_not_read_with_calibration_from_board_false(start_node):
    node, log, reads = start_node(stored(H12_LEFT), angles=H12_RIGHT, calibration_from_board=False)
    assert reads == [] and in_use(node) == parameters(node) == H12_RIGHT
