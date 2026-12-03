"""The calibration table of firmware/openrb_gripper_bridge, without a board.

gripper_table.h is built for this machine with firmware/test/gripper_table_capi.cpp (g++ needed).
The first tests feed it instruction packets byte by byte and compare its status packets. The
others connect the Dynamixel SDK's Protocol 1.0 packet handler to it through a simulated port and
run magpie_control.board_calibration and the dxl_setup calibration command. The simulated port
sends packets to the table at bc.TABLE_BAUD and to an empty servo bus at any other rate, as the
bridge sketch does.
"""
import ctypes
import shutil
import subprocess
from pathlib import Path

import pytest
from dynamixel_sdk import PacketHandler

from magpie_control import board_calibration as bc
from magpie_control.dxl_setup import calibration, parse_angle_pairs

ROOT = Path(__file__).resolve().parents[1]
SKETCH = ROOT / 'firmware' / 'openrb_gripper_bridge'
CAPI = ROOT / 'firmware' / 'test' / 'gripper_table_capi.cpp'

PING, READ, WRITE = 0x01, 0x02, 0x03
ERR_RANGE, ERR_CHECKSUM, ERR_INSTRUCTION = 0x08, 0x10, 0x40

# The left gripper of GOLEM's h12_grippers.launch.py, in degrees.
LEFT = dict(finger1theta_min=87.98, finger1theta_90=144.37, finger1theta_max=170.97,
            finger2theta_min=136.01, finger2theta_90=162.91, finger2theta_max=211.73)


def instruction(dxl_id, inst, params=()):
    body = [dxl_id, len(params) + 2, inst, *params]
    return bytes([0xFF, 0xFF, *body, ~sum(body) & 0xFF])


def status(error, params=()):
    body = [bc.BOARD_ID, len(params) + 2, error, *params]
    return bytes([0xFF, 0xFF, *body, ~sum(body) & 0xFF])


class Board:
    """The table built for this machine; the bytes it sends wait in a queue for take()."""

    def __init__(self, lib):
        self.lib = lib

    def feed(self, data):
        self.lib.gt_feed(bytes(data), len(data))

    def take(self):
        buffer = ctypes.create_string_buffer(4096)
        count = self.lib.gt_take(buffer, len(buffer))
        return buffer.raw[:count]

    def ask(self, packet):
        self.feed(packet)
        return self.take()

    def table(self):
        buffer = ctypes.create_string_buffer(bc.TABLE_SIZE)
        self.lib.gt_read_table(buffer)
        return buffer.raw

    def flash(self):
        buffer = ctypes.create_string_buffer(bc.TABLE_SIZE)
        self.lib.gt_read_flash(buffer)
        return buffer.raw


class SimulatedPort:
    """Stands in for the SDK's PortHandler, opened at the servo bus's rate."""

    def __init__(self, board, answering=True):
        self.board = board
        self.answering = answering   # False: a board with the stock bridge firmware
        self.baudrate = 1_000_000
        self.is_open = True
        self.is_using = False
        self.bus = []                # (rate, packet) for each packet sent to the servo bus

    def getBaudRate(self):
        return self.baudrate

    def setBaudRate(self, baudrate):
        self.baudrate = baudrate
        self.is_open = True
        return True

    def openPort(self):
        self.is_open = True
        return True

    def closePort(self):
        self.is_open = False

    def clearPort(self):
        pass

    def writePort(self, packet):
        assert self.is_open
        if self.answering and self.baudrate == bc.TABLE_BAUD:
            self.board.feed(packet)
        else:
            self.bus.append((self.baudrate, bytes(packet)))
        return len(packet)

    def readPort(self, length):
        buffer = ctypes.create_string_buffer(length)
        count = self.board.lib.gt_take(buffer, length)
        return list(buffer.raw[:count])

    def setPacketTimeout(self, packet_length):
        pass

    def setPacketTimeoutMillis(self, msec):
        pass

    def isPacketTimeout(self):
        return True   # the table answers inside feed(), so a byte not there now never arrives


@pytest.fixture(scope='module')
def lib(tmp_path_factory):
    compiler = shutil.which('g++')
    if compiler is None:
        pytest.skip('g++ is needed to build the firmware table for this machine')
    library = tmp_path_factory.mktemp('gripper_table') / 'libgripper_table.so'
    subprocess.run([compiler, '-std=c++17', '-Wall', '-Wextra', '-Werror', '-shared', '-fPIC',
                    '-I', str(SKETCH), str(CAPI), '-o', str(library)], check=True)
    lib = ctypes.CDLL(str(library))
    buffer = ctypes.POINTER(ctypes.c_char)
    lib.gt_feed.argtypes = [ctypes.c_char_p, ctypes.c_int]
    lib.gt_take.argtypes = [buffer, ctypes.c_int]
    lib.gt_take.restype = ctypes.c_int
    lib.gt_write_flash.argtypes = [ctypes.c_char_p]
    lib.gt_read_flash.argtypes = [buffer]
    lib.gt_read_table.argtypes = [buffer]
    lib.gt_set_save_succeeds.argtypes = [ctypes.c_int]
    lib.gt_restarts.restype = ctypes.c_int
    return lib


@pytest.fixture
def board(lib):
    lib.gt_upload()
    return Board(lib)


@pytest.fixture
def bus(board):
    return SimulatedPort(board), PacketHandler(1.0)


# --- the table, packet by packet --------------------------------------------------------------

def test_ping_and_fixed_fields(board):
    assert board.ask(instruction(bc.BOARD_ID, PING)) == status(0)
    assert board.ask(instruction(bc.BOARD_ID, READ, [0, 8])) == status(
        0, [0x47, 0x4D, 2, bc.BOARD_ID, 0, 0, 0, 0])


def test_other_ids_and_broadcasts_get_no_reply(board):
    board.feed(instruction(1, READ, [36, 11]))
    board.feed(instruction(254, 0x83, [30, 2, 1, 0x00, 0x02, 2, 0xFF, 0x01]))
    assert board.take() == b''


def test_write_changes_ram_until_saved(board):
    angles = bytes([0xD4, 0x21, 0xF8, 0x39, 0xBE, 0x41, 0x8C, 0x32, 0xB8, 0x38, 0x94, 0x52])
    assert board.ask(instruction(bc.BOARD_ID, WRITE, [bc.ADDR_ANGLES, *angles])) == status(0)
    assert board.ask(instruction(bc.BOARD_ID, READ, [bc.ADDR_ANGLES, 12])) == status(0, angles)
    assert board.table()[bc.ADDR_VALID] == 0 and board.flash() == b'\xFF' * bc.TABLE_SIZE

    assert board.ask(instruction(bc.BOARD_ID, WRITE, [bc.ADDR_SAVE, bc.SAVE_KEY])) == status(0)
    flash = board.flash()
    assert flash[bc.ADDR_VALID] == 1 and flash[bc.ADDR_FORMAT] == bc.FORMAT_VERSION
    assert flash[bc.ADDR_ANGLES:bc.ADDR_ANGLES + 12] == angles

    board.lib.gt_restart()
    assert board.table() == flash


def test_blank_or_uploaded_row_stores_no_calibration(board):
    for row in (b'\xFF' * bc.TABLE_SIZE, bytes(bc.TABLE_SIZE)):
        board.lib.gt_write_flash(row)
        board.lib.gt_restart()
        table = board.table()
        assert table[bc.ADDR_VALID] == 0 and table[bc.ADDR_ANGLES] == 0
        assert table[bc.ADDR_ID] == bc.BOARD_ID


def test_errors(board):
    assert board.ask(instruction(bc.BOARD_ID, WRITE, [bc.ADDR_ID, 7])) == status(ERR_RANGE)
    assert board.table()[bc.ADDR_ID] == bc.BOARD_ID
    assert board.ask(instruction(bc.BOARD_ID, WRITE, [36, 1, 2, 3])) == status(ERR_RANGE)
    assert board.ask(instruction(bc.BOARD_ID, READ, [60, 8])) == status(ERR_RANGE)
    assert board.ask(instruction(bc.BOARD_ID, WRITE, [bc.ADDR_SAVE, 1])) == status(ERR_RANGE)
    assert board.ask(instruction(bc.BOARD_ID, 0x06)) == status(ERR_INSTRUCTION)
    corrupted = bytearray(instruction(bc.BOARD_ID, PING))
    corrupted[-1] ^= 0x01
    assert board.ask(bytes(corrupted)) == status(ERR_CHECKSUM)


def test_parser_finds_the_next_packet(board):
    board.feed(bytes([0x00, 0x12, 0xFF, 0x00, 0xFF]))   # noise
    ping = b'\xFF' + instruction(bc.BOARD_ID, PING)      # a third 0xFF in the header
    assert board.ask(ping[:3]) == b''
    assert board.ask(ping[3:]) == status(0)


def test_failed_save_and_erase(board):
    board.lib.gt_set_save_succeeds(0)
    assert board.ask(instruction(bc.BOARD_ID, WRITE, [bc.ADDR_SAVE, bc.SAVE_KEY])) == status(
        ERR_INSTRUCTION)
    board.lib.gt_set_save_succeeds(1)
    board.ask(instruction(bc.BOARD_ID, WRITE, [bc.ADDR_ANGLES, 1, 2]))
    board.ask(instruction(bc.BOARD_ID, WRITE, [bc.ADDR_SAVE, bc.SAVE_KEY]))
    assert board.ask(instruction(bc.BOARD_ID, WRITE, [bc.ADDR_SAVE, bc.ERASE_KEY])) == status(0)
    flash = board.flash()
    assert flash[bc.ADDR_VALID] == 0 and flash[bc.ADDR_ANGLES] == 0
    assert flash[bc.ADDR_MODEL] == 0x47 and flash[bc.ADDR_ID] == bc.BOARD_ID


# --- through the Dynamixel SDK ----------------------------------------------------------------

def test_stock_firmware_reads_none(board):
    port, packet_handler = SimulatedPort(board, answering=False), PacketHandler(1.0)
    assert not bc.board_answers(port, packet_handler)
    assert bc.read_calibration(port, packet_handler) is None
    assert port.getBaudRate() == 1_000_000
    assert {rate for rate, _ in port.bus} == {bc.TABLE_BAUD}


def test_table_answers_only_at_its_rate(bus):
    port, packet_handler = bus
    assert packet_handler.ping(port, bc.BOARD_ID)[1] != 0   # at 1 Mbps the packet goes to the bus
    assert port.bus == [(1_000_000, instruction(bc.BOARD_ID, PING))]
    assert bc.board_answers(port, packet_handler)
    assert port.getBaudRate() == 1_000_000 and len(port.bus) == 1


def test_new_board_answers_without_calibration(bus):
    port, packet_handler = bus
    with bc.table_rate(port):
        model, result, error = packet_handler.ping(port, bc.BOARD_ID)
    assert (model, error) == (bc.MODEL_NUMBER, 0)
    assert bc.read_calibration(port, packet_handler) is None


def test_write_survives_restart(board, bus):
    port, packet_handler = bus
    written = bc.BoardCalibration(angles=LEFT, finger_ids=(1, 2), label='h12 left')
    assert bc.write_calibration(port, packet_handler, written) == written
    board.lib.gt_restart()
    assert bc.read_calibration(port, packet_handler) == written
    board.lib.gt_upload()
    assert bc.read_calibration(port, packet_handler) is None


def test_restart_keeps_the_table(board, bus):
    port, packet_handler = bus
    written = bc.write_calibration(port, packet_handler,
                                   bc.BoardCalibration(angles=LEFT, label='h12 left'))
    bc.restart_board(port, packet_handler)
    assert board.lib.gt_restarts() == 1 and not port.is_open
    port.openPort()
    assert bc.read_calibration(port, packet_handler) == written
    assert port.bus == []


def test_angles_are_stored_to_hundredths(bus):
    port, packet_handler = bus
    angles = dict(LEFT, finger1theta_min=87.984, finger2theta_max=-12.5)
    stored = bc.write_calibration(port, packet_handler, bc.BoardCalibration(angles=angles))
    assert stored.angles['finger1theta_min'] == 87.98
    assert stored.angles['finger2theta_max'] == -12.5


def test_failed_save_raises(board, bus):
    port, packet_handler = bus
    board.lib.gt_set_save_succeeds(0)
    with pytest.raises(bc.BoardCalibrationError, match='save'):
        bc.write_calibration(port, packet_handler, bc.BoardCalibration(angles=LEFT))


def test_servo_traffic_between_calibration_reads(bus):
    port, packet_handler = bus
    bc.write_calibration(port, packet_handler, bc.BoardCalibration(angles=LEFT))
    # A SYNC_WRITE of goal positions 1023 and 255 goes to the servo bus at 1 Mbps.
    packet_handler.syncWriteTxOnly(port, 30, 2, [1, 0xFF, 0x03, 2, 0xFF, 0x00], 6)
    assert packet_handler.read2ByteTxRx(port, 1, 36)[1] != 0   # no servo on the simulated bus
    assert [rate for rate, _ in port.bus] == [1_000_000, 1_000_000]
    assert bc.read_calibration(port, packet_handler).angles == LEFT


def test_calibration_command_keeps_values_not_given(bus):
    port, packet_handler = bus
    with pytest.raises(ValueError, match='all six'):
        calibration(port, packet_handler, angles={'finger1theta_90': 145.0})
    calibration(port, packet_handler, angles=LEFT, label='h12 left')
    stored = calibration(port, packet_handler, angles={'finger1theta_90': 145.0})
    assert stored.angles == dict(LEFT, finger1theta_90=145.0) and stored.label == 'h12 left'
    assert calibration(port, packet_handler) == stored
    assert calibration(port, packet_handler, erase=True) is None


def test_parse_angle_pairs():
    assert parse_angle_pairs(['finger1theta_min=87.98', 'finger2theta_90=162.91']) == {
        'finger1theta_min': 87.98, 'finger2theta_90': 162.91}
    for bad in ('finger3theta_min=1', 'finger1theta_min', 'finger1theta_min=x'):
        with pytest.raises(ValueError):
            parse_angle_pairs([bad])


def test_encode_and_decode_checks():
    with pytest.raises(ValueError, match='label'):
        bc.BoardCalibration(angles=LEFT, label='x' * 17).encode()
    with pytest.raises(ValueError, match='int16'):
        bc.BoardCalibration(angles=dict(LEFT, finger1theta_max=400.0)).encode()
    with pytest.raises(bc.BoardCalibrationError, match='model 0x000C'):
        bc.BoardCalibration.decode(bytes([12, 0]) + bytes(36))   # an AX-12A at the ID
