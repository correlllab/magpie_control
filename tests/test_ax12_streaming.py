"""Streaming AX-12 interface: one block read per servo, one SYNC_WRITE per command.

Runs the real Ax12 and Gripper classes over a fake Dynamixel SDK (no hardware)
that keeps a 50-byte control table per servo and logs every transaction, so the
tests count bus packets and check their bytes.
"""
import sys
import time
import types

import pytest
from dynamixel_sdk import COMM_RX_TIMEOUT, COMM_SUCCESS

# gripper.py imports the eFlesh/AnySkin driver at module level; it is not needed here.
if 'anyskin' not in sys.modules:
    sys.modules['anyskin'] = types.SimpleNamespace(AnySkinProcess=object)

from magpie_control import gripper as gripper_module  # noqa: E402
from magpie_control.ax12 import Ax12, Ax12CommError  # noqa: E402

# Angles of the MAGPIE gripper calibrated on 2026-11-18 (ACWArob cleanup_v2, config/robot.yaml).
NEW_GRIPPER_ANGLES = dict(
    finger1theta_min=86.6, finger1theta_90=148.4, finger1theta_max=168.3,
    finger2theta_min=129.4, finger2theta_90=145.2, finger2theta_max=211.4,
)


class FakeSerial:
    def __init__(self):
        self.input_resets = 0

    def reset_input_buffer(self):
        self.input_resets += 1


class FakePort:
    def __init__(self):
        self.ser = FakeSerial()
        self.baudrate = 1_000_000

    def getBaudRate(self):
        return self.baudrate

    def setBaudRate(self, baudrate):
        self.baudrate = baudrate
        return True


class FakePacketHandler:
    """Serves reads from per-servo control tables and logs every transaction."""

    def __init__(self, ids=(1, 2)):
        self.tables = {i: bytearray(50) for i in ids}
        self.log = []
        self.timeout_ids = set()
        self.short_ids = set()
        self.alarm = {}
        # A crude servo: with motion_step > 0, each state read first moves the servo up to
        # motion_step units toward its goal. A finger stops at stops[id], an object, and then
        # reads a load of stiffness units per servo unit that its goal lies past the object,
        # with bit 10 set for finger 1 as the squeeze bench recorded. The load register takes a new
        # value only every load_refresh_reads state reads, as the AX-12's did about every 131 ms.
        self.motion_step = 0
        self.stops = {}
        self.stiffness = 0.0
        self.close_sign = {1: 1, 2: -1}
        self.load_refresh_reads = 1
        self.state_reads = {i: 0 for i in ids}

    def move(self, dxl_id):
        table = self.tables[dxl_id]
        goal = table[30] | table[31] << 8
        position = table[36] | table[37] << 8
        position += max(-self.motion_step, min(self.motion_step, goal - position))
        load = 0
        stop = self.stops.get(dxl_id)
        if stop is not None:
            sign = self.close_sign[dxl_id]
            if sign * (position - stop) >= 0:
                position = stop
                load = min(1023, max(0, int(self.stiffness * sign * (goal - stop))))
        self.set_word(dxl_id, 36, position)
        if self.state_reads[dxl_id] % self.load_refresh_reads == 0:
            self.set_word(dxl_id, 40, load | (1024 if load and self.close_sign[dxl_id] > 0 else 0))
        self.state_reads[dxl_id] += 1

    def set_word(self, dxl_id, address, value):
        self.tables[dxl_id][address] = value & 0xFF
        self.tables[dxl_id][address + 1] = value >> 8

    def readTxRx(self, port, dxl_id, address, length):
        self.log.append(('read', dxl_id, address, length))
        if self.motion_step and address == 36:
            self.move(dxl_id)
        if dxl_id in self.timeout_ids:
            return [], COMM_RX_TIMEOUT, 0
        data = list(self.tables[dxl_id][address:address + length])
        if dxl_id in self.short_ids:
            data = data[:-1]
        return data, COMM_SUCCESS, self.alarm.get(dxl_id, 0)

    def ping(self, port, dxl_id):
        """The servos answer at 1 Mbps. Nothing answers at another rate or ID, as on a board with
        the stock bridge firmware, which has no calibration table at ID 200."""
        self.log.append(('ping', dxl_id, port.getBaudRate()))
        if dxl_id in self.tables and dxl_id not in self.timeout_ids and port.getBaudRate() == 1_000_000:
            return 12, COMM_SUCCESS, 0
        return 0, COMM_RX_TIMEOUT, 0

    def read1ByteTxRx(self, port, dxl_id, address):
        self.log.append(('read', dxl_id, address, 1))
        return self.tables[dxl_id][address], COMM_SUCCESS, 0

    def read2ByteTxRx(self, port, dxl_id, address):
        self.log.append(('read', dxl_id, address, 2))
        table = self.tables[dxl_id]
        return table[address] | (table[address + 1] << 8), COMM_SUCCESS, 0

    def write1ByteTxRx(self, port, dxl_id, address, value):
        self.log.append(('write', dxl_id, address, value))
        self.tables[dxl_id][address] = value
        return COMM_SUCCESS, 0

    def write2ByteTxRx(self, port, dxl_id, address, value):
        self.log.append(('write', dxl_id, address, value))
        self.set_word(dxl_id, address, value)
        return COMM_SUCCESS, 0

    def syncWriteTxOnly(self, port, start_address, data_length, param, param_length):
        self.log.append(('sync_write', start_address, data_length, list(param[:param_length])))
        for i in range(0, param_length, 1 + data_length):
            dxl_id = param[i]
            self.tables[dxl_id][start_address:start_address + data_length] = bytes(param[i + 1:i + 1 + data_length])
        return COMM_SUCCESS

    def getTxRxResult(self, result):
        return f'result {result}'

    def getRxPacketError(self, error):
        return f'error {error}'


@pytest.fixture
def bus(monkeypatch):
    handler = FakePacketHandler()

    def fake_connect(cls):
        cls.portHandler = FakePort()
        cls.packetHandler = handler
        cls.CONNECTED = True

    monkeypatch.setattr(Ax12, 'connect', classmethod(fake_connect))
    monkeypatch.setattr(Ax12, 'portHandler', FakePort(), raising=False)
    monkeypatch.setattr(Ax12, 'packetHandler', handler, raising=False)
    return handler


@pytest.fixture
def gripper(bus):
    g = gripper_module.Gripper(servoport='fake-port', **NEW_GRIPPER_ANGLES)
    bus.log.clear()
    return g


def put_state(bus, dxl_id, position, speed=0, load=0, voltage=120, temperature=33, moving=0):
    bus.set_word(dxl_id, 36, position)
    bus.set_word(dxl_id, 38, speed)
    bus.set_word(dxl_id, 40, load)
    bus.tables[dxl_id][42] = voltage
    bus.tables[dxl_id][43] = temperature
    bus.tables[dxl_id][46] = moving


def test_read_state_is_one_block_read_decoded_little_endian(bus):
    put_state(bus, 1, position=0x0234, speed=1024 + 17, load=1100, voltage=121, temperature=35, moving=1)
    state = Ax12(1).read_state()
    assert bus.log == [('read', 1, 36, 11)]
    assert (state.position, state.speed_raw, state.load_raw) == (0x0234, 1041, 1100)
    assert (state.voltage, state.temperature, state.moving, state.hw_error) == (12.1, 35, True, 0)
    assert state.t_end_ns >= state.t_start_ns


def test_read_state_raises_on_timeout_and_drops_stale_input(bus):
    bus.timeout_ids.add(2)
    with pytest.raises(Ax12CommError):
        Ax12(2).read_state()
    assert Ax12.portHandler.ser.input_resets == 1


def test_read_state_raises_on_short_packet(bus):
    bus.short_ids.add(1)
    with pytest.raises(Ax12CommError):
        Ax12(1).read_state()


def test_read_state_returns_servo_alarm_with_the_data(bus):
    put_state(bus, 1, position=400)
    bus.alarm[1] = 0x20  # overload
    state = Ax12(1).read_state()
    assert (state.position, state.hw_error) == (400, 0x20)


def test_sync_write_is_one_packet_of_ids_and_little_endian_goals(bus):
    Ax12.sync_write_goal_positions({1: 300, 2: 700})
    assert bus.log == [('sync_write', 30, 2, [1, 0x2C, 0x01, 2, 0xBC, 0x02])]


@pytest.mark.parametrize('goal', [-1, 1024])
def test_sync_write_rejects_goals_outside_the_register_range(bus, goal):
    with pytest.raises(ValueError):
        Ax12.sync_write_goal_positions({1: goal})
    assert bus.log == []


def test_gripper_read_state_takes_two_reads_and_matches_the_blocking_getters(gripper, bus):
    put_state(bus, 1, position=420, load=1100, temperature=34)
    put_state(bus, 2, position=600, load=140, temperature=36)
    state = gripper.read_state()
    assert bus.log == [('read', 1, 36, 11), ('read', 2, 36, 11)]
    assert state['aperture'] == pytest.approx(gripper.get_aperture())
    assert state['aperture_left'] == pytest.approx(gripper.get_aperture(finger='left'))
    assert state['aperture_right'] == pytest.approx(gripper.get_aperture(finger='right'))
    # get_force('both') lists the right finger first.
    assert [state['force_right'], state['force_left']] == pytest.approx(gripper.get_force(finger='both'))
    assert state['force'] == pytest.approx(sum(gripper.get_force(finger='both')) / 2)
    assert (state['temperature_left'], state['temperature_right']) == (34, 36)
    assert (state['position_left'], state['position_right']) == (420, 600)


def test_command_aperture_is_one_sync_write_without_reads(gripper, bus):
    goals = gripper.command_aperture(60.0)
    assert len(bus.log) == 1 and bus.log[0][0] == 'sync_write'
    assert set(goals) == {1, 2}


def earlier_goals(gripper, aperture):
    """The goals that set_goal_aperture(aperture, 'both') wrote one servo at a time before."""
    theta = gripper.aperture_to_theta(aperture / 2.0)
    return {1: gripper.theta_to_position(theta, finger='left'),
            2: gripper.theta_to_position(theta, finger='right')}


def test_set_goal_aperture_sends_the_earlier_goals_in_one_sync_write(gripper, bus):
    for aperture in (20.0, 45.5, 60.0, 90.0):
        bus.log.clear()
        assert gripper.set_goal_aperture(aperture, record_load=False, disable_wait=True) is None
        assert [entry[0] for entry in bus.log] == ['sync_write']
        assert gripper.command_aperture(aperture) == earlier_goals(gripper, aperture)


def test_set_goal_aperture_returns_when_the_fingers_arrive(gripper, bus):
    bus.motion_step = 8
    put_state(bus, 1, 300)
    put_state(bus, 2, 700)
    goals = earlier_goals(gripper, 60.0)
    state = gripper.set_goal_aperture(60.0, record_load=False)
    assert (state['position_left'], state['position_right']) == (goals[1], goals[2])
    travel = max(abs(goals[1] - 300), abs(goals[2] - 700))
    assert sum(entry[0] == 'read' for entry in bus.log) <= 2 * (travel // 8 + 2)


def test_set_goal_aperture_returns_when_an_object_stops_the_fingers(gripper, bus):
    bus.motion_step = 8
    bus.stops = {1: 400, 2: 600}
    put_state(bus, 1, 300)
    put_state(bus, 2, 700)
    start = time.perf_counter()
    state = gripper.set_goal_aperture(20.0, record_load=False)
    elapsed = time.perf_counter() - start
    assert (state['position_left'], state['position_right']) == (400, 600)
    assert 0.1 <= elapsed < 0.5   # still for 0.1 s; the fixed wait allowed 2.6 s for this travel


def test_open_and_close_send_one_sync_write_each(gripper, bus):
    gripper.open_gripper()
    gripper.close_gripper()
    assert [entry[0] for entry in bus.log] == ['sync_write', 'sync_write']
    opened, closed = int((86.6 + 4) * 1023 / 300), int((211.4 - 4) * 1023 / 300)
    assert bus.log[0][3] == [1, opened & 0xFF, opened >> 8, 2, closed & 0xFF, closed >> 8]


def test_reset_overload_restores_the_force_limit_set_last(gripper, bus):
    def limits():
        return [bus.tables[i][34] | bus.tables[i][35] << 8 for i in (1, 2)]

    gripper.set_force(15.0)   # 7.5 N per finger
    assert limits() == [int(gripper.N_to_load(7.5))] * 2 == [341, 341]
    for i in (1, 2):
        bus.set_word(i, 34, 0)   # what an overload shutdown leaves
    gripper.reset_overload()
    assert limits() == [341, 341]
    gripper.reset_parameters()
    assert limits() == [200, 200] and gripper.torque == 200


def test_command_positions_clamps_each_finger_to_its_calibrated_range(gripper, bus):
    # 86.6-168.3 deg and 129.4-211.4 deg are 296-573 and 442-720 servo units.
    assert gripper.goal_position_limits('left') == (296, 573)
    assert gripper.goal_position_limits('right') == (442, 720)
    assert gripper.command_positions(left=100, right=2000) == {1: 296, 2: 720}
    assert gripper.command_positions(right=500) == {2: 500}
    assert bus.log[-1] == ('sync_write', 30, 2, [2, 0xF4, 0x01])


def test_command_aperture_rejects_a_finger_aperture_outside_the_linkage(gripper, bus):
    with pytest.raises(ValueError):
        gripper.command_aperture(100.0, finger='left')
    assert bus.log == []
