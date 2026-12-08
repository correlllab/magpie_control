#!/usr/bin/env python3
"""Save, or put back, the RAM settings and position of a Magpie gripper's two AX-12A servos.

    servo_state.py save PORT FILE
    servo_state.py restore PORT FILE
    servo_state.py show PORT

save reads torque enable, the compliance margins and slopes, goal position, moving speed, torque
limit, punch and present position of IDs 1 and 2 at 1 Mbps and writes them to FILE as JSON.
restore moves both servos back to the saved present position at speed 100 and torque limit 300,
waits up to 4 s for them to stop, then writes the saved settings, torque enable last. A goal
position written to an AX-12A turns its torque on, so the saved goal is written only when the
torque was on. show prints torque enable, goal and present position, moving speed and torque limit.

Only the Dynamixel SDK is imported, so the same file works with every version of magpie_control.
"""
import json
import sys
import time

from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler

IDS = (1, 2)
REGISTERS = {  # name: (address, size) in the AX-12A control table
    'torque_enable': (24, 1), 'cw_compliance_margin': (26, 1), 'ccw_compliance_margin': (27, 1),
    'cw_compliance_slope': (28, 1), 'ccw_compliance_slope': (29, 1), 'goal_position': (30, 2),
    'moving_speed': (32, 2), 'torque_limit': (34, 2), 'present_position': (36, 2), 'moving': (46, 1),
    'punch': (48, 2),
}
SETTINGS = ('cw_compliance_margin', 'ccw_compliance_margin', 'cw_compliance_slope', 'ccw_compliance_slope',
            'moving_speed', 'torque_limit', 'punch')


def read(packet, port, dxl_id, name):
    address, size = REGISTERS[name]
    reader = packet.read1ByteTxRx if size == 1 else packet.read2ByteTxRx
    value, comm, _ = reader(port, dxl_id, address)
    if comm != COMM_SUCCESS:
        raise IOError(f'id {dxl_id} {name}: {packet.getTxRxResult(comm)}')
    return value


def write(packet, port, dxl_id, name, value):
    address, size = REGISTERS[name]
    writer = packet.write1ByteTxRx if size == 1 else packet.write2ByteTxRx
    comm, _ = writer(port, dxl_id, address, value)
    if comm != COMM_SUCCESS:
        raise IOError(f'id {dxl_id} {name}: {packet.getTxRxResult(comm)}')


def main():
    if not (len(sys.argv) == 4 and sys.argv[1] in ('save', 'restore') or len(sys.argv) == 3 and sys.argv[1] == 'show'):
        raise SystemExit(__doc__)
    command, device = sys.argv[1:3]
    path = sys.argv[3] if len(sys.argv) == 4 else None
    port, packet = PortHandler(device), PacketHandler(1.0)
    if not (port.openPort() and port.setBaudRate(1_000_000)):
        raise SystemExit(f'cannot open {device}')
    try:
        if command == 'show':
            for i in IDS:
                print(device.split('OpenRB-150_')[-1].split('-if')[0][-4:], 'id', i, {name: read(packet, port, i, name) for name in (
                    'torque_enable', 'goal_position', 'present_position', 'moving_speed', 'torque_limit')})
            return
        if command == 'save':
            saved = {str(i): {name: read(packet, port, i, name) for name in REGISTERS if name != 'moving'}
                     for i in IDS}
            with open(path, 'w') as f:
                json.dump(saved, f, indent=1)
            print('saved', json.dumps(saved))
            return
        with open(path) as f:
            saved = json.load(f)
        for i in IDS:
            write(packet, port, i, 'moving_speed', 100)
            write(packet, port, i, 'torque_limit', 300)
            write(packet, port, i, 'goal_position', saved[str(i)]['present_position'])
        time.sleep(0.1)
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline and any(read(packet, port, i, 'moving') for i in IDS):
            time.sleep(0.05)
        for i in IDS:
            s = saved[str(i)]
            for name in SETTINGS:
                write(packet, port, i, name, s[name])
            if s['torque_enable']:
                write(packet, port, i, 'goal_position', s['goal_position'])
            write(packet, port, i, 'torque_enable', s['torque_enable'])
        now = {i: {name: read(packet, port, i, name)
                   for name in ('torque_enable', 'moving_speed', 'torque_limit', 'present_position')}
               for i in IDS}
        print('restored', json.dumps(now))
    finally:
        port.closePort()


if __name__ == '__main__':
    main()
