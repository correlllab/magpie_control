#!/usr/bin/env python3
"""Utilities to discover and configure AX-12 Dynamixel motors.

This helper is intended for first-time bring-up of fresh motors.
"""

from __future__ import annotations

import argparse
import glob
from dataclasses import dataclass
from typing import Iterable

from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler

from magpie_control.board_calibration import (
    ANGLE_NAMES,
    BOARD_ID,
    BoardCalibration,
    board_answers,
    erase_calibration,
    read_calibration,
    write_calibration,
)

AX12_PROTOCOL_VERSION = 1.0
AX12_ADDR_ID = 3
AX12_ADDR_BAUD = 4
# Return delay time: the servo waits 2 us x this value before its status packet.
# Factory value 250 (500 us). EEPROM: it survives power cycles.
AX12_ADDR_RETURN_DELAY = 5
# Status return level: 0 = reply to PING only, 1 = also to READ, 2 = to every instruction.
AX12_ADDR_STATUS_RETURN_LEVEL = 16

# Common baud-rate settings for AX-12A.
# Formula: baud = 2_000_000 / (value + 1)
AX12_BAUD_TO_REG = {
    1_000_000: 1,
    500_000: 3,
    400_000: 4,
    250_000: 7,
    200_000: 9,
    115_200: 16,
    57_600: 34,
    19_200: 103,
    9_600: 207,
}


@dataclass(frozen=True)
class Detection:
    port: str
    baudrate: int
    motor_id: int
    model_number: int


def candidate_ports() -> list[str]:
    """Return likely serial ports for USB Dynamixel adapters on Linux."""
    ports = sorted(set(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")))
    return ports


def _open_port(port: str, baudrate: int) -> tuple[PortHandler, PacketHandler] | tuple[None, None]:
    port_handler = PortHandler(port)
    packet_handler = PacketHandler(AX12_PROTOCOL_VERSION)

    if not port_handler.openPort():
        return None, None
    if not port_handler.setBaudRate(baudrate):
        port_handler.closePort()
        return None, None

    # Some USB-serial adapters can block indefinitely on writes when hardware
    # is disconnected or unpowered. Keep timeouts short for bring-up scans.
    if hasattr(port_handler, "ser") and port_handler.ser is not None:
        port_handler.ser.timeout = 0.2
        port_handler.ser.write_timeout = 0.2

    return port_handler, packet_handler


def ping_id(port: str, baudrate: int, motor_id: int) -> Detection | None:
    """Ping a specific ID on one port/baud and return detection info if found."""
    handlers = _open_port(port, baudrate)
    if handlers == (None, None):
        return None

    port_handler, packet_handler = handlers
    try:
        model_number, comm_result, dxl_error = packet_handler.ping(port_handler, motor_id)
        if comm_result == COMM_SUCCESS and dxl_error == 0:
            return Detection(port, baudrate, motor_id, model_number)
        return None
    finally:
        port_handler.closePort()


def scan(
    ports: Iterable[str],
    baudrates: Iterable[int],
    id_min: int,
    id_max: int,
) -> list[Detection]:
    """Scan ids on all provided ports/bauds."""
    detections: list[Detection] = []
    for port in ports:
        for baud in baudrates:
            handlers = _open_port(port, baud)
            if handlers == (None, None):
                continue

            port_handler, packet_handler = handlers
            try:
                for motor_id in range(id_min, id_max + 1):
                    try:
                        model_number, comm_result, dxl_error = packet_handler.ping(port_handler, motor_id)
                    except Exception:
                        # Continue scanning if one ID transaction fails.
                        continue

                    if comm_result == COMM_SUCCESS and dxl_error == 0:
                        detections.append(Detection(port, baud, motor_id, model_number))
            finally:
                port_handler.closePort()
    return detections


def set_id(port: str, baudrate: int, current_id: int, new_id: int) -> None:
    if not (0 <= current_id <= 253 and 0 <= new_id <= 253):
        raise ValueError("IDs must be in [0, 253].")

    handlers = _open_port(port, baudrate)
    if handlers == (None, None):
        raise RuntimeError(f"Could not open {port} at {baudrate} bps")

    port_handler, packet_handler = handlers
    try:
        _, comm_result, dxl_error = packet_handler.write1ByteTxRx(
            port_handler, current_id, AX12_ADDR_ID, new_id
        )
        if comm_result != COMM_SUCCESS:
            raise RuntimeError(packet_handler.getTxRxResult(comm_result))
        if dxl_error != 0:
            raise RuntimeError(packet_handler.getRxPacketError(dxl_error))
    finally:
        port_handler.closePort()


def set_baud(port: str, baudrate: int, motor_id: int, new_baud: int) -> None:
    if new_baud not in AX12_BAUD_TO_REG:
        supported = ", ".join(str(v) for v in sorted(AX12_BAUD_TO_REG))
        raise ValueError(f"Unsupported new baudrate {new_baud}. Supported: {supported}")

    handlers = _open_port(port, baudrate)
    if handlers == (None, None):
        raise RuntimeError(f"Could not open {port} at {baudrate} bps")

    port_handler, packet_handler = handlers
    try:
        _, comm_result, dxl_error = packet_handler.write1ByteTxRx(
            port_handler, motor_id, AX12_ADDR_BAUD, AX12_BAUD_TO_REG[new_baud]
        )
        if comm_result != COMM_SUCCESS:
            raise RuntimeError(packet_handler.getTxRxResult(comm_result))
        if dxl_error != 0:
            raise RuntimeError(packet_handler.getRxPacketError(dxl_error))
    finally:
        port_handler.closePort()


def parse_angle_pairs(pairs: Iterable[str]) -> dict[str, float]:
    """Parse NAME=DEGREES pairs, e.g. finger1theta_min=87.98, into a dict of finger angles."""
    angles = {}
    for pair in pairs:
        name, sep, value = pair.partition("=")
        if not sep or name not in ANGLE_NAMES:
            raise ValueError(f"expected NAME=DEGREES with NAME one of {', '.join(ANGLE_NAMES)}; "
                             f"got {pair!r}")
        angles[name] = float(value)
    return angles


def calibration(
    port_handler,
    packet_handler,
    board_id: int = BOARD_ID,
    angles: dict[str, float] | None = None,
    finger_ids: tuple[int, int] | None = None,
    label: str | None = None,
    erase: bool = False,
) -> BoardCalibration | None:
    """Read, change or erase the calibration table on the OpenRB-150; return what it then stores.

    Values not given keep the stored ones. With no table stored, all six angles must be given.
    """
    if erase:
        erase_calibration(port_handler, packet_handler, board_id)
        return read_calibration(port_handler, packet_handler, board_id)
    stored = read_calibration(port_handler, packet_handler, board_id)
    if not angles and finger_ids is None and label is None:
        return stored
    merged = dict(stored.angles) if stored else {}
    merged.update(angles or {})
    missing = [n for n in ANGLE_NAMES if n not in merged]
    if missing:
        raise ValueError("no calibration stored yet, so all six angles are needed; "
                         f"missing {', '.join(missing)}")
    if finger_ids is None:
        finger_ids = stored.finger_ids if stored else (1, 2)
    if label is None:
        label = stored.label if stored else ""
    new = BoardCalibration(angles=merged, finger_ids=tuple(finger_ids), label=label)
    return write_calibration(port_handler, packet_handler, new, board_id)


def read_timing(port: str, baudrate: int, motor_ids: Iterable[int]) -> dict[int, tuple[int, int]]:
    """Return {id: (return delay register, status return level)} for each motor."""
    handlers = _open_port(port, baudrate)
    if handlers == (None, None):
        raise RuntimeError(f"Could not open {port} at {baudrate} bps")

    port_handler, packet_handler = handlers
    timing = {}
    try:
        for motor_id in motor_ids:
            values = []
            for address in (AX12_ADDR_RETURN_DELAY, AX12_ADDR_STATUS_RETURN_LEVEL):
                value, comm_result, dxl_error = packet_handler.read1ByteTxRx(
                    port_handler, motor_id, address
                )
                if comm_result != COMM_SUCCESS:
                    raise RuntimeError(f"id {motor_id}: {packet_handler.getTxRxResult(comm_result)}")
                values.append(value)
            timing[motor_id] = (values[0], values[1])
    finally:
        port_handler.closePort()
    return timing


def set_return_delay(port: str, baudrate: int, motor_id: int, value: int) -> int:
    """Write the return delay register (EEPROM) and return the value read back."""
    if not 0 <= value <= 254:
        raise ValueError("Return delay must be in [0, 254] (units of 2 us).")

    handlers = _open_port(port, baudrate)
    if handlers == (None, None):
        raise RuntimeError(f"Could not open {port} at {baudrate} bps")

    port_handler, packet_handler = handlers
    try:
        comm_result, dxl_error = packet_handler.write1ByteTxRx(
            port_handler, motor_id, AX12_ADDR_RETURN_DELAY, value
        )
        if comm_result != COMM_SUCCESS:
            raise RuntimeError(packet_handler.getTxRxResult(comm_result))
        if dxl_error != 0:
            raise RuntimeError(packet_handler.getRxPacketError(dxl_error))
        readback, comm_result, _ = packet_handler.read1ByteTxRx(
            port_handler, motor_id, AX12_ADDR_RETURN_DELAY
        )
        if comm_result != COMM_SUCCESS:
            raise RuntimeError(packet_handler.getTxRxResult(comm_result))
        return readback
    finally:
        port_handler.closePort()


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Discover/configure AX-12 motors")
    sub = parser.add_subparsers(dest="cmd", required=True)

    scan_parser = sub.add_parser("scan", help="Scan ports, bauds, and IDs")
    scan_parser.add_argument(
        "--ports",
        nargs="*",
        default=None,
        help="Ports to scan. Default: auto-detect /dev/ttyACM* and /dev/ttyUSB*",
    )
    scan_parser.add_argument(
        "--bauds",
        nargs="+",
        type=int,
        default=[1_000_000, 57_600],
        help="Baudrates to scan (default: 1000000 57600)",
    )
    scan_parser.add_argument("--id-min", type=int, default=0, help="Minimum ID to scan")
    scan_parser.add_argument("--id-max", type=int, default=30, help="Maximum ID to scan")

    set_id_parser = sub.add_parser("set-id", help="Change a motor ID")
    set_id_parser.add_argument("--port", required=True, help="Serial port, e.g., /dev/ttyACM0")
    set_id_parser.add_argument("--baud", type=int, default=1_000_000, help="Current baudrate")
    set_id_parser.add_argument("--current-id", type=int, required=True, help="Current motor ID")
    set_id_parser.add_argument("--new-id", type=int, required=True, help="New motor ID")

    set_baud_parser = sub.add_parser("set-baud", help="Change motor baudrate")
    set_baud_parser.add_argument("--port", required=True, help="Serial port, e.g., /dev/ttyACM0")
    set_baud_parser.add_argument("--baud", type=int, default=1_000_000, help="Current baudrate")
    set_baud_parser.add_argument("--id", type=int, required=True, help="Motor ID")
    set_baud_parser.add_argument("--new-baud", type=int, required=True, help="New baudrate")

    cal_parser = sub.add_parser(
        "calibration",
        help="Read or write the finger angles stored on the OpenRB-150 "
             "(firmware/openrb_gripper_bridge)",
    )
    cal_parser.add_argument("--port", required=True, help="Serial port, e.g., /dev/ttyACM0")
    cal_parser.add_argument("--baud", type=int, default=1_000_000,
                            help="Baudrate of the servo bus")
    cal_parser.add_argument("--id", type=int, default=BOARD_ID,
                            help=f"ID of the table (default: {BOARD_ID})")
    cal_action = cal_parser.add_mutually_exclusive_group()
    cal_action.add_argument(
        "--set",
        nargs="+",
        metavar="NAME=DEGREES",
        help="Angles to store, e.g. finger1theta_min=87.98; names as the gripper_node parameters",
    )
    cal_parser.add_argument("--finger-ids", type=int, nargs=2, metavar=("FINGER1", "FINGER2"),
                            help="Servo IDs of finger 1 and finger 2 (default: 1 2)")
    cal_parser.add_argument("--label", help="Name of the gripper, at most 16 ASCII characters")
    cal_action.add_argument("--erase", action="store_true", help="Clear the stored table")

    timing_parser = sub.add_parser(
        "timing", help="Show (and optionally set) return delay and status return level"
    )
    timing_parser.add_argument("--port", required=True, help="Serial port, e.g., /dev/ttyACM0")
    timing_parser.add_argument("--baud", type=int, default=1_000_000, help="Current baudrate")
    timing_parser.add_argument("--ids", type=int, nargs="+", default=[1, 2], help="Motor IDs")
    timing_parser.add_argument(
        "--set-return-delay",
        type=int,
        default=None,
        metavar="N",
        help="Write the return delay register (EEPROM) to N (2 us units; factory 250)",
    )

    return parser.parse_args()


def main() -> int:
    args = _parse_args()

    if args.cmd == "scan":
        ports = args.ports if args.ports else candidate_ports()
        if not ports:
            print("No candidate serial ports found (/dev/ttyACM* or /dev/ttyUSB*)")
            return 1

        print(f"Scanning ports={ports}, bauds={args.bauds}, ids={args.id_min}..{args.id_max}")
        found = scan(ports=ports, baudrates=args.bauds, id_min=args.id_min, id_max=args.id_max)
        if not found:
            print("No motors found.")
            return 2

        print("Detected motors:")
        for d in found:
            print(
                f"  port={d.port} baud={d.baudrate} id={d.motor_id} model={d.model_number}"
            )
        return 0

    if args.cmd == "set-id":
        print(
            "Changing motor ID. Make sure only ONE motor with the current ID is connected to the bus."
        )
        set_id(
            port=args.port,
            baudrate=args.baud,
            current_id=args.current_id,
            new_id=args.new_id,
        )
        verify = ping_id(args.port, args.baud, args.new_id)
        if verify is None:
            print(
                "ID write sent, but verification ping failed at the same baud. "
                "If you also changed baud previously, rescan with that baud."
            )
            return 3
        print(f"Verified new ID={args.new_id} on {args.port} @ {args.baud}")
        return 0

    if args.cmd == "set-baud":
        old_baud = args.baud
        print(
            "Changing baudrate. Verification is done by pinging at the new baud."
        )
        set_baud(port=args.port, baudrate=old_baud, motor_id=args.id, new_baud=args.new_baud)
        verify = ping_id(args.port, args.new_baud, args.id)
        if verify is None:
            print("Baud write sent, but verification ping at new baud failed.")
            return 3
        print(f"Verified ID={args.id} on {args.port} @ {args.new_baud}")
        return 0

    if args.cmd == "calibration":
        angles = parse_angle_pairs(args.set) if args.set else None
        handlers = _open_port(args.port, args.baud)
        if handlers == (None, None):
            raise RuntimeError(f"Could not open {args.port} at {args.baud} bps")
        port_handler, packet_handler = handlers
        try:
            if not board_answers(port_handler, packet_handler, args.id):
                print(f"Nothing answers at ID {args.id}: the board runs the stock bridge "
                      "firmware, or the port is another one.")
                return 2
            stored = calibration(port_handler, packet_handler, args.id, angles=angles,
                                 finger_ids=args.finger_ids, label=args.label, erase=args.erase)
        finally:
            port_handler.closePort()
        if stored is None:
            print(f"No calibration stored at ID {args.id} on {args.port}")
            return 0
        print(f"Calibration at ID {args.id} on {args.port}: label={stored.label!r} "
              f"finger_ids={stored.finger_ids[0]} {stored.finger_ids[1]}")
        for name in ANGLE_NAMES:
            print(f"  {name} = {stored.angles[name]:.2f}")
        return 0

    if args.cmd == "timing":
        if args.set_return_delay is not None:
            for motor_id in args.ids:
                readback = set_return_delay(args.port, args.baud, motor_id, args.set_return_delay)
                print(f"id {motor_id}: return delay set to {readback}")
                if readback != args.set_return_delay:
                    print(f"id {motor_id}: read back {readback}, expected {args.set_return_delay}")
                    return 3
        for motor_id, (delay, level) in read_timing(args.port, args.baud, args.ids).items():
            print(f"id {motor_id}: return delay {delay} ({2 * delay} us), status return level {level}")
        return 0

    return 1


if __name__ == "__main__":
    raise SystemExit(main())
