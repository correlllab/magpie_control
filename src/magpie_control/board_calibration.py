"""Gripper calibration stored on the OpenRB-150.

The bridge firmware in firmware/openrb_gripper_bridge passes packets between USB and the servo bus
as the stock firmware does. While the host keeps the USB port at TABLE_BAUD (38,400 baud), the
firmware answers Dynamixel Protocol 1.0 PING, READ and WRITE at ID 200 from a 64-byte table in the
board's flash, and the servo bus receives nothing. The table stores the six finger angles of the
gripper node (finger1theta_min, _90, _max, finger2theta_min, _90, _max) as int16 in 0.01 degree,
the two servo IDs and a 16-byte label. The functions below switch the port to TABLE_BAUD for their
transactions and back to its previous rate. A board with the stock firmware sends the packets to
the servo bus at 38,400 baud, where no servo answers, and read_calibration returns None.

    from magpie_control.board_calibration import read_calibration
    calibration = read_calibration(port_handler, packet_handler)   # BoardCalibration or None
"""
from __future__ import annotations

import struct
from contextlib import contextmanager
from dataclasses import dataclass

from dynamixel_sdk import COMM_SUCCESS

BOARD_ID = 200
TABLE_BAUD = 38400
MODEL_NUMBER = 0x4D47
FORMAT_VERSION = 1
TABLE_SIZE = 64
ADDR_MODEL = 0
ADDR_ID = 3
ADDR_FORMAT = 6
ADDR_VALID = 7
ADDR_ANGLES = 8
ADDR_FINGER_IDS = 20
ADDR_LABEL = 22
LABEL_LENGTH = 16
WRITABLE_END = 38
ADDR_SAVE = 62
SAVE_KEY = 0x5A
ERASE_KEY = 0xE5
RESTART_KEY = 0xA5

ANGLE_NAMES = ('finger1theta_min', 'finger1theta_90', 'finger1theta_max',
               'finger2theta_min', 'finger2theta_90', 'finger2theta_max')


class BoardCalibrationError(RuntimeError):
    """A transaction with the table failed, or the device at the ID has another model number."""


@dataclass(frozen=True)
class BoardCalibration:
    angles: dict          # ANGLE_NAMES -> degrees, rounded to 0.01
    finger_ids: tuple = (1, 2)
    label: str = ''

    def encode(self) -> bytes:
        """The writable part of the table, addresses ADDR_ANGLES to WRITABLE_END - 1."""
        missing = [n for n in ANGLE_NAMES if n not in self.angles]
        if missing:
            raise ValueError(f'missing angles: {missing}')
        centi = [round(float(self.angles[n]) * 100) for n in ANGLE_NAMES]
        if any(not -32768 <= c <= 32767 for c in centi):
            raise ValueError(f'angles out of the int16 range in 0.01 degree: {self.angles}')
        label = self.label.encode('ascii')
        if len(label) > LABEL_LENGTH:
            raise ValueError(f'label longer than {LABEL_LENGTH} bytes: {self.label!r}')
        return (struct.pack('<6h', *centi) + bytes(int(i) for i in self.finger_ids)
                + label.ljust(LABEL_LENGTH, b'\0'))

    @classmethod
    def decode(cls, table: bytes) -> BoardCalibration | None:
        """The calibration in a table read from address 0; None when none is stored."""
        if len(table) < WRITABLE_END:
            raise ValueError(f'need {WRITABLE_END} bytes of the table, got {len(table)}')
        model = table[ADDR_MODEL] | table[ADDR_MODEL + 1] << 8
        if model != MODEL_NUMBER:
            raise BoardCalibrationError(f'the device reports model 0x{model:04X}; '
                                        f'a calibration table reports 0x{MODEL_NUMBER:04X}')
        if table[ADDR_VALID] != 1 or table[ADDR_FORMAT] != FORMAT_VERSION:
            return None
        centi = struct.unpack_from('<6h', bytes(table), ADDR_ANGLES)
        label = bytes(table[ADDR_LABEL:ADDR_LABEL + LABEL_LENGTH]).split(b'\0', 1)[0]
        return cls(angles={n: c / 100.0 for n, c in zip(ANGLE_NAMES, centi)},
                   finger_ids=(table[ADDR_FINGER_IDS], table[ADDR_FINGER_IDS + 1]),
                   label=label.decode('ascii', 'replace'))


def angle_differences(stored: dict, given: dict, tolerance: float) -> dict:
    """{name: (stored, given)} for each finger angle that differs by more than tolerance degrees."""
    return {n: (stored[n], given[n]) for n in ANGLE_NAMES if abs(stored[n] - given[n]) > tolerance}


def fingers_exchanged(stored: dict, given: dict, tolerance: float) -> bool:
    """True when given assigns to each finger the angles stored for the other finger."""
    other = {n.replace('finger1', 'finger2') if n.startswith('finger1') else n.replace('finger2', 'finger1'): v
             for n, v in given.items()}
    return not angle_differences(stored, other, tolerance)


def _check(packet_handler, result, error, what):
    if result != COMM_SUCCESS:
        raise BoardCalibrationError(f'{what}: {packet_handler.getTxRxResult(result)}')
    if error:
        raise BoardCalibrationError(f'{what}: {packet_handler.getRxPacketError(error)}')


@contextmanager
def table_rate(port_handler):
    """Keep the port at TABLE_BAUD inside the block and restore its previous rate afterwards."""
    previous = port_handler.getBaudRate()
    if previous == TABLE_BAUD:
        yield
        return
    if not port_handler.setBaudRate(TABLE_BAUD):
        raise BoardCalibrationError(f'the port refused {TABLE_BAUD} baud')
    try:
        yield
    finally:
        port_handler.setBaudRate(previous)


def board_answers(port_handler, packet_handler, board_id: int = BOARD_ID) -> bool:
    """True when a device answers a PING at board_id."""
    with table_rate(port_handler):
        _, result, _ = packet_handler.ping(port_handler, board_id)
    return result == COMM_SUCCESS


def read_calibration(port_handler, packet_handler,
                     board_id: int = BOARD_ID) -> BoardCalibration | None:
    """The stored calibration; None when nothing answers at board_id or no table is stored."""
    with table_rate(port_handler):
        if not board_answers(port_handler, packet_handler, board_id):
            return None
        data, result, error = packet_handler.readTxRx(port_handler, board_id, 0, WRITABLE_END)
    _check(packet_handler, result, error, f'read of the calibration table at ID {board_id}')
    return BoardCalibration.decode(bytes(data))


def write_calibration(port_handler, packet_handler, calibration: BoardCalibration,
                      board_id: int = BOARD_ID) -> BoardCalibration:
    """Write the calibration, save it to the board's flash and return what the board reads back."""
    payload = list(calibration.encode())
    with table_rate(port_handler):
        result, error = packet_handler.writeTxRx(port_handler, board_id, ADDR_ANGLES,
                                                 len(payload), payload)
        _check(packet_handler, result, error, f'write of the calibration table at ID {board_id}')
        result, error = packet_handler.write1ByteTxRx(port_handler, board_id, ADDR_SAVE, SAVE_KEY)
        _check(packet_handler, result, error, f'save of the calibration table at ID {board_id}')
        stored = read_calibration(port_handler, packet_handler, board_id)
    if stored is None or stored.encode() != calibration.encode():
        raise BoardCalibrationError(f'the board read back {stored}, not {calibration}')
    return stored


def erase_calibration(port_handler, packet_handler, board_id: int = BOARD_ID) -> None:
    """Clear the table in RAM and in flash."""
    with table_rate(port_handler):
        result, error = packet_handler.write1ByteTxRx(port_handler, board_id, ADDR_SAVE, ERASE_KEY)
    _check(packet_handler, result, error, f'erase of the calibration table at ID {board_id}')


def restart_board(port_handler, packet_handler, board_id: int = BOARD_ID) -> None:
    """Restart the board without erasing anything, then close the port.

    The board leaves USB and enumerates again about a second later; open the port after that.
    setup() of the firmware reads the table from flash, so a restart shows what a power cycle
    would keep.
    """
    if port_handler.getBaudRate() != TABLE_BAUD and not port_handler.setBaudRate(TABLE_BAUD):
        raise BoardCalibrationError(f'the port refused {TABLE_BAUD} baud')
    result, error = packet_handler.write1ByteTxRx(port_handler, board_id, ADDR_SAVE, RESTART_KEY)
    port_handler.closePort()
    _check(packet_handler, result, error, f'restart of the board at ID {board_id}')
