#!/usr/bin/env python3
"""Back up or replace the sketch of one OpenRB-150 with bossac, without opening any other serial port.

    openrb_flash.py backup PORT OUT.bin [--bossac PATH]
    openrb_flash.py write PORT IMAGE.bin [--bossac PATH]

PORT is the board's /dev/serial/by-id/ path. The board enters its bootloader when its port is opened
at 1200 baud and DTR drops, as in the upload of the Arduino IDE (upload.use_1200bps_touch of the
OpenRB-150 board package 0.2.1). The board package's reset handler (cores/arduino/Reset.cpp) first
erases the sketch's first 256-byte row, so the bootloader then stays until an image is written, and
a backup taken after the touch has 0xFF in that row. With --usb-port the board must already be in
its bootloader on that physical USB port (for example 1-3.4.2), and no touch is made. The bootloader's port is the ttyACM device that then appears on
the same physical USB port, and bossac is always given that port: bossac 1.7.0 scans every serial
port when it has none. backup reads the whole application area (bossac -r); write erases, writes
and verifies the image (bossac -e -w -v, the board package's upload recipe). bossac's -R then
restarts the board, and the script waits for PORT to come back.
"""
import argparse
import glob
import hashlib
import os
import subprocess
import sys
import time

import serial


def usb_device_dir(tty):
    """sysfs directory of the USB device behind /dev/ttyACMx (holds idVendor, idProduct, serial)."""
    interface = os.path.realpath(f'/sys/class/tty/{os.path.basename(tty)}/device')
    return os.path.dirname(interface)


def describe(tty):
    d = usb_device_dir(tty)
    info = {'tty': tty, 'usb_port': os.path.basename(d)}
    for key in ('idVendor', 'idProduct', 'product', 'serial'):
        try:
            with open(os.path.join(d, key)) as f:
                info[key] = f.read().strip()
        except OSError:
            pass
    return info


def wait_for(predicate, timeout_s, what):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        found = predicate()
        if found:
            return found
        time.sleep(0.1)
    raise SystemExit(f'{what} did not appear within {timeout_s} s')


def bootloader_port(port):
    """Touch PORT at 1200 baud and return the bootloader's tty on the same USB port."""
    app = describe(os.path.realpath(port))
    print('sketch port', app)
    if subprocess.run(['fuser', app['tty']], capture_output=True).returncode == 0:
        raise SystemExit(f"another program has {app['tty']} open")
    touch = serial.Serial()
    touch.port, touch.baudrate = app['tty'], 1200
    touch.open()
    touch.dtr = False
    touch.close()
    # The sketch's device goes away, then the bootloader's comes up on the same USB port.
    wait_for(lambda: not os.path.exists(port) or describe(os.path.realpath(port)).get('idProduct') != app['idProduct'],
             10, 'the restart into the bootloader')

    def candidate():
        for tty in sorted(glob.glob('/dev/ttyACM*')):
            info = describe(tty)
            if info['usb_port'] == app['usb_port']:
                return info
        return None
    boot = wait_for(candidate, 10, 'the bootloader port')
    print('bootloader port', boot)
    time.sleep(0.5)
    return boot


def run_bossac(bossac, args):
    print('$', ' '.join([bossac] + args), flush=True)
    result = subprocess.run([bossac] + args, capture_output=True, text=True)
    sys.stdout.write(result.stdout + result.stderr)
    if result.returncode != 0:
        raise SystemExit(f'bossac exited with {result.returncode}')


def md5(path):
    with open(path, 'rb') as f:
        return hashlib.md5(f.read()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('command', choices=('backup', 'write'))
    parser.add_argument('port', help='/dev/serial/by-id/ path of the OpenRB-150')
    parser.add_argument('file', help='backup file to write, or image to upload')
    parser.add_argument('--bossac', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'bossac'))
    parser.add_argument('--usb-port', help='the board is already in its bootloader on this USB port; no touch')
    args = parser.parse_args()
    if '/dev/serial/by-id/' not in args.port or 'OpenRB-150' not in args.port:
        raise SystemExit('PORT must be an OpenRB-150 /dev/serial/by-id/ path')
    if args.usb_port:
        found = [describe(t) for t in sorted(glob.glob('/dev/ttyACM*')) if describe(t)['usb_port'] == args.usb_port]
        if len(found) != 1 or found[0].get('idVendor') != '2f5d' or found[0].get('product') != 'OpenRB':
            raise SystemExit(f'no OpenRB-150 bootloader on USB port {args.usb_port}: {found}')
        boot = found[0]
        print('bootloader port', boot)
    else:
        boot = bootloader_port(args.port)
    name = os.path.basename(boot['tty'])
    if args.command == 'backup':
        run_bossac(args.bossac, [f'--port={name}', '-U', 'true', '-i', '-r', args.file, '-R'])
        print(f'backup {args.file}: {os.path.getsize(args.file)} bytes, md5 {md5(args.file)}')
    else:
        print(f'image {args.file}: {os.path.getsize(args.file)} bytes, md5 {md5(args.file)}')
        run_bossac(args.bossac, ['-i', '-d', f'--port={name}', '-U', 'true', '-i', '-e', '-w', '-v', args.file, '-R'])
    wait_for(lambda: os.path.exists(args.port), 15, args.port)
    time.sleep(1.0)
    print('back up as', describe(os.path.realpath(args.port)))


if __name__ == '__main__':
    main()
