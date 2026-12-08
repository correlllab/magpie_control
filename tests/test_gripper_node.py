"""gripper_node's ROS interface over a simulated bus, called as GOLEM's golem_skills calls it.

The node runs in this process with the real Gripper and Ax12 classes over the fake Dynamixel SDK of
test_ax12_streaming.py. The tests call its services and topics through rclpy clients and check the
responses and the bus packets. golem_skills (correlllab/GOLEM, core_ws/src/golem_skills/base.py)
calls set_position with speed 1.0, set_force with 15 N before every close, close, and, five times a
second while an object is held, reset_overload and then close, each with a timeout of 0.15 s; it
reads position from state.

The tests need ROS 2 Humble and magpie_msgs from a built workspace, and are skipped without them:

    source /opt/ros/humble/setup.bash && source ~/ws_ctrl/install/setup.bash
    python3 -m pytest tests/test_gripper_node.py -p no:launch_testing -p no:launch_ros
"""
import os
import threading
import time
import types
import uuid

import pytest

# Domain and namespace of their own, so that the test nodes meet no other ROS graph.
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_DOMAIN_ID'] = os.environ.get('MAGPIE_TEST_ROS_DOMAIN_ID', '97')

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('magpie_msgs')

from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from std_msgs.msg import Float64  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from magpie_msgs.msg import GripperState  # noqa: E402
from magpie_msgs.srv import SetGripperForce, SetGripperPosition  # noqa: E402

# test_ax12_streaming stubs the eFlesh driver that gripper.py imports.
from test_ax12_streaming import (  # noqa: E402
    NEW_GRIPPER_ANGLES, FakePacketHandler, FakePort, earlier_goals, put_state)
from magpie_control.ax12 import Ax12  # noqa: E402
from magpie_control import gripper_node as gripper_node_module  # noqa: E402

GOLEM_CALL_TIMEOUT_S = 0.15
OPEN = (int((86.6 + 4) * 1023 / 300), int((211.4 - 4) * 1023 / 300))
CLOSED = (int((168.3 - 4) * 1023 / 300), int((129.4 + 4) * 1023 / 300))


def words(bus, address):
    return [bus.tables[i][address] | bus.tables[i][address + 1] << 8 for i in (1, 2)]


def sync_goals(entry):
    """{servo id: goal} of a logged SYNC_WRITE of goal positions."""
    _, address, length, param = entry
    assert (address, length) == (30, 2)
    return {param[i]: param[i + 1] | param[i + 2] << 8 for i in range(0, len(param), 3)}


class Golem:
    """A client node that calls the gripper node's services as golem_skills does."""

    def __init__(self, namespace):
        self.node = rclpy.create_node(f'golem_like_client_{uuid.uuid4().hex[:6]}', namespace=namespace)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.clients = {}

    def call(self, srv_type, name, request=None, timeout=5.0):
        """(response, seconds from the call to the response)"""
        client = self.clients.get(name)
        if client is None:
            client = self.clients[name] = self.node.create_client(srv_type, f'gripper/{name}')
            assert client.wait_for_service(timeout_sec=10.0), f'gripper/{name} not available'
        start = time.perf_counter()
        future = client.call_async(request if request is not None else srv_type.Request())
        self.executor.spin_until_future_complete(future, timeout_sec=timeout)
        assert future.done(), f'gripper/{name} gave no response within {timeout} s'
        return future.result(), time.perf_counter() - start

    def spin_until(self, condition, timeout=5.0):
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.02)
        return condition()


@pytest.fixture(scope='module')
def ros():
    bus = FakePacketHandler()
    monkeypatch = pytest.MonkeyPatch()

    def fake_connect(cls):
        cls.portHandler = FakePort()
        cls.packetHandler = bus
        cls.CONNECTED = True

    monkeypatch.setattr(Ax12, 'connect', classmethod(fake_connect))
    put_state(bus, 1, OPEN[0])
    put_state(bus, 2, OPEN[1])
    namespace = f'/test_{uuid.uuid4().hex[:8]}'
    args = ['--ros-args', '-r', f'__ns:={namespace}',
            '-p', 'auto_detect_port:=false', '-p', 'port:=fake-port']
    for name, value in NEW_GRIPPER_ANGLES.items():
        args += ['-p', f'{name}:={value}']
    rclpy.init(args=args)
    node = gripper_node_module.GripperNode()
    startup_log = list(bus.log)
    node.timer.cancel()   # state reads would interleave with the packets of the services; see test_state_*
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    golem = Golem(namespace)
    try:
        yield types.SimpleNamespace(bus=bus, node=node, golem=golem, namespace=namespace,
                                    startup_log=startup_log)
    finally:
        executor.shutdown(timeout_sec=1.0)
        golem.node.destroy_node()
        node.destroy_node()
        rclpy.shutdown()
        monkeypatch.undo()


@pytest.fixture
def bus(ros):
    ros.bus.motion_step = 0
    ros.bus.stops = {}
    ros.bus.alarm = {}
    ros.bus.log.clear()
    return ros.bus


def test_services_topics_and_action_keep_their_names_and_types(ros):
    expected_services = {
        'gripper/open': 'std_srvs/srv/Trigger',
        'gripper/close': 'std_srvs/srv/Trigger',
        'gripper/calibrate': 'std_srvs/srv/Trigger',
        'gripper/reset_parameters': 'std_srvs/srv/Trigger',
        'gripper/reset_overload': 'std_srvs/srv/Trigger',
        'gripper/set_position': 'magpie_msgs/srv/SetGripperPosition',
        'gripper/set_force': 'magpie_msgs/srv/SetGripperForce',
        'gripper/deligrasp/_action/send_goal': 'magpie_msgs/action/DeliGrasp_SendGoal',
    }
    graph = ros.golem.node

    def services():
        return dict(graph.get_service_names_and_types_by_node('gripper_node', ros.namespace))

    ros.golem.spin_until(lambda: len(services()) >= len(expected_services), timeout=5.0)
    services = services()
    for name, srv_type in expected_services.items():
        assert services.get(f'{ros.namespace}/{name}') == [srv_type], name
    publishers = dict(graph.get_publisher_names_and_types_by_node('gripper_node', ros.namespace))
    assert publishers[f'{ros.namespace}/gripper/state'] == ['magpie_msgs/msg/GripperState']
    subscriptions = dict(graph.get_subscriber_names_and_types_by_node('gripper_node', ros.namespace))
    assert subscriptions[f'{ros.namespace}/gripper/command_aperture'] == ['std_msgs/msg/Float64']


def test_startup_writes_the_default_speed_and_torque_limit_and_moves_nothing(ros):
    writes = {(entry[1], entry[2]): entry[3] for entry in ros.startup_log if entry[0] == 'write'}
    assert writes[(1, 32)] == writes[(2, 32)] == 0        # moving speed: speed control off
    assert writes[(1, 34)] == writes[(2, 34)] == 600      # torque limit
    assert not [entry for entry in ros.startup_log if entry[0] == 'sync_write' or entry[1:3] == (1, 30)]


def test_startup_finds_no_board_table_at_38400_baud_and_keeps_the_launch_angles(ros):
    # The simulated board answers nothing at ID 200, as one with the stock bridge firmware.
    assert [entry for entry in ros.startup_log if entry[0] == 'ping'] == [('ping', 200, 38400)]
    assert Ax12.portHandler.getBaudRate() == 1_000_000
    gripper = ros.node.gripper
    assert (gripper.Finger1theta_min, gripper.Finger2theta_max) == (86.6, 211.4)


def test_state_is_published_at_50_hz_by_default(ros):
    assert ros.node.timer.timer_period_ns == 20_000_000


def test_open_and_close_send_one_sync_write_each_within_golems_timeout(ros, bus):
    for name, goals in (('open', OPEN), ('close', CLOSED)):
        bus.log.clear()
        response, seconds = ros.golem.call(Trigger, name)
        assert response.success, response.message
        assert len(bus.log) == 1 and sync_goals(bus.log[0]) == {1: goals[0], 2: goals[1]}
        assert seconds < GOLEM_CALL_TIMEOUT_S


def test_set_force_sets_the_torque_limit_of_both_fingers(ros, bus):
    response, _ = ros.golem.call(SetGripperForce, 'set_force', SetGripperForce.Request(max_force=15.0))
    assert response.success and response.message == 'Force limit set to 15.00 N'
    assert bus.log == [('write', 1, 34, 341), ('write', 2, 34, 341)]


def test_grip_hold_ticks_restore_the_force_limit_after_an_overload(ros, bus):
    ros.golem.call(SetGripperForce, 'set_force', SetGripperForce.Request(max_force=15.0))
    ros.golem.call(Trigger, 'close')
    for tick in range(5):
        for i in (1, 2):
            bus.set_word(i, 34, 0)        # what an overload shutdown leaves
        bus.alarm = {1: 0x20, 2: 0x20}
        bus.log.clear()
        reset, reset_s = ros.golem.call(Trigger, 'reset_overload')
        assert reset.success, reset.message
        assert words(bus, 34) == [341, 341]
        assert [entry[0] for entry in bus.log if entry[0] != 'write'] == []   # the fingers stay
        close, close_s = ros.golem.call(Trigger, 'close')
        assert close.success and sync_goals(bus.log[-1]) == {1: CLOSED[0], 2: CLOSED[1]}
        assert reset_s < GOLEM_CALL_TIMEOUT_S and close_s < GOLEM_CALL_TIMEOUT_S


def test_set_position_moves_both_fingers_in_one_packet_and_reports_the_aperture(ros, bus):
    put_state(bus, 1, OPEN[0])
    put_state(bus, 2, OPEN[1])
    bus.motion_step = 8
    bus.log.clear()
    response, _ = ros.golem.call(SetGripperPosition, 'set_position',
                                 SetGripperPosition.Request(position=60.0, speed=1.0))
    assert response.success, response.message
    assert bus.log[:2] == [('write', 1, 32, 1023), ('write', 2, 32, 1023)]
    syncs = [entry for entry in bus.log if entry[0] == 'sync_write']
    goals = earlier_goals(ros.node.gripper, 60.0)
    assert len(syncs) == 1 and sync_goals(syncs[0]) == goals
    # The call returned once both fingers were within 2 servo units of their goals.
    assert all(abs(position - goal) <= 2 for position, goal in zip(words(bus, 36), (goals[1], goals[2])))
    assert response.actual_position == pytest.approx(60.0, abs=1.0)
    assert response.message == f'Gripper position set to {response.actual_position:.2f} mm'


def test_set_position_without_speed_keeps_the_moving_speed(ros, bus):
    bus.motion_step = 50
    response, _ = ros.golem.call(SetGripperPosition, 'set_position',
                                 SetGripperPosition.Request(position=80.0, speed=0.0))
    assert response.success
    assert not [entry for entry in bus.log if entry[0] == 'write' and entry[2] == 32]


def test_reset_parameters_writes_the_node_defaults_and_opens(ros, bus):
    ros.golem.call(SetGripperForce, 'set_force', SetGripperForce.Request(max_force=15.0))
    bus.log.clear()
    response, _ = ros.golem.call(Trigger, 'reset_parameters')
    assert response.success
    assert words(bus, 34) == [600, 600] and words(bus, 32) == [0, 0]
    assert sync_goals([e for e in bus.log if e[0] == 'sync_write'][-1]) == {1: OPEN[0], 2: OPEN[1]}


def test_command_aperture_topic_sends_one_sync_write_per_finite_message(ros, bus):
    publisher = ros.golem.node.create_publisher(Float64, 'gripper/command_aperture', 1)
    assert ros.golem.spin_until(lambda: publisher.get_subscription_count() > 0)
    for value in (float('nan'), 45.0):
        publisher.publish(Float64(data=value))
        ros.golem.spin_until(lambda: any(entry[0] == 'sync_write' for entry in bus.log), timeout=1.0)
    syncs = [entry for entry in bus.log if entry[0] == 'sync_write']
    assert len(syncs) == 1 and sync_goals(syncs[0]) == earlier_goals(ros.node.gripper, 45.0)
    ros.golem.node.destroy_publisher(publisher)


def test_state_topic_reports_both_fingers_from_two_block_reads(ros, bus):
    put_state(bus, 1, 420, load=1100, temperature=34)
    put_state(bus, 2, 600, load=140, temperature=36)
    expected = ros.node.gripper.read_state()
    received = []
    subscription = ros.golem.node.create_subscription(GripperState, 'gripper/state', received.append, 10)
    bus.log.clear()
    ros.node.timer.reset()
    try:
        assert ros.golem.spin_until(lambda: len(received) >= 3, timeout=5.0)
    finally:
        ros.node.timer.cancel()
        ros.golem.node.destroy_subscription(subscription)
    message = received[-1]
    assert message.position == pytest.approx(expected['aperture'])
    assert list(message.finger_positions) == pytest.approx([expected['aperture_right'], expected['aperture_left']])
    assert message.force == pytest.approx(expected['force'])
    assert message.temperature == pytest.approx(35.0)
    assert set(entry for entry in bus.log) == {('read', 1, 36, 11), ('read', 2, 36, 11)}
