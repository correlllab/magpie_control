#!/usr/bin/env python3
"""Record when each piece of an AX-12 status packet reaches the host through the OpenRB-150 bridge.

For each of N READ instructions (Protocol 1.0, ID 1, address 36), the time of the write and the time and size of
every non-empty read from the tty are stored. Read only: no register is written.

usage: chunk_probe.py PORT N LENGTH OUT.json [GAP_US]

GAP_US: idle time before each write; -1 (default) varies it from 500 to 1280 us.
"""
import json
import sys
import time

import serial

port, n, length, out = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
gap_us = float(sys.argv[5]) if len(sys.argv) > 5 else -1
ID, ADDR = 1, 36
body = [ID, 4, 2, ADDR, length]
packet = bytes([0xFF, 0xFF] + body + [(~sum(body)) & 0xFF])
reply_len = 6 + length

ser = serial.Serial(port, 1_000_000, timeout=0)
time.sleep(0.2)
ser.reset_input_buffer()
pc = time.perf_counter_ns
rows = []
for k in range(n):
    got = 0
    pieces = []
    t0 = pc()
    ser.write(packet)
    t1 = pc()
    while got < reply_len:
        w = ser.in_waiting
        if w:
            data = ser.read(w)
            pieces.append(((pc() - t0) / 1e3, len(data)))
            got += len(data)
        elif pc() - t0 > 20_000_000:
            break
    rows.append({'write_us': (t1 - t0) / 1e3, 'pieces': pieces, 'bytes': got})
    if gap_us < 0:
        time.sleep(0.0005 + (k % 7) * 0.00013)  # vary the phase of the next write against the USB frames
    elif gap_us > 0:
        t_end = pc() + int(gap_us * 1e3)
        if gap_us > 2000:
            time.sleep((gap_us - 1000) / 1e6)
        while pc() < t_end:
            pass
ser.close()
json.dump({'port': port, 'gap_us': gap_us, 'length': length, 'reply_len': reply_len, 'rows': rows}, open(out, 'w'))
done = [r for r in rows if r['bytes'] == reply_len]
lat = sorted(r['pieces'][-1][0] for r in done)
print(f'gap {gap_us:.0f} us: {len(done)}/{n} complete; write median {sorted(r["write_us"] for r in done)[len(done)//2]:.0f} us; reply median {lat[len(lat) // 2]:.0f} us; pieces per reply',
      {k: sum(len(r["pieces"]) == k for r in done) for k in range(1, 8)})
