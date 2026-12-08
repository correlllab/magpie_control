#!/bin/bash
# Phase 11 on wxie-pc, after the physical reset: PR 5's sketch v2 (table at 38,400 baud), its timing, the stored
# table across a restart, the node; then torque-limit sag tests and the grasp script (PR 4) without an object.
#   phase11.sh v2       upload bridge_v2.bin (board in the bootloader: no touch) + two read-only bus runs
#   phase11.sh calib    write the angles, restart the board (no erase), read them back, node with calibration_from_board
#   phase11.sh force    4 Hz +-20 mm tracking at torque limits 400, 600, 800 (speed 0): supply voltage and restarts
#   phase11.sh grasp    grasp_hold.py without an object: 5 s at 2 N, 200 Hz log
#   phase11.sh stock    upload the stock usb_to_dynamixel image (needs one 1200 bps touch)
B=$HOME/magpie_bw
R=$B/results
FW=$B/fw
BOSSAC=$FW/bossac
BENCH=$B/bench/ax12_bench.py
BR=$B/branch/src
CAL2=$B/calib2/src
ANG="86.6 148.4 168.3 129.4 145.2 211.4"
filter() { grep -v -i "succe\|closed\|eflesh\|auto-detect" || true; }
run() { echo "=== $(date +%T) $*"; "$@" 2>&1 | filter; }

touch1200() {  # the sketch's USB stack resets into the bootloader on a 1200 bps open and close
  python3 -c "
import serial
s = serial.Serial('/dev/ttyACM0', 1200)
s.dtr = False
s.close()"
}

wait_reenumeration() {  # wait for /dev/ttyACM0 to go and come back
  for i in $(seq 1 50); do [ -e /dev/ttyACM0 ] || break; sleep 0.1; done
  [ -e /dev/ttyACM0 ] && { echo "port did not go away"; return 1; }
  for i in $(seq 1 100); do [ -e /dev/ttyACM0 ] && break; sleep 0.1; done
  [ -e /dev/ttyACM0 ] || { echo "port did not come back"; return 1; }
  sleep 1
  udevadm info -q property -n /dev/ttyACM0 | grep -E "ID_MODEL=|ID_SERIAL_SHORT|ID_MM_DEVICE_IGNORE"
}

reset_board() {  # 1200 bps touch into the bootloader, then reset into the sketch; the flash is unchanged
  touch1200
  wait_reenumeration > /dev/null || return 1
  $BOSSAC --port=ttyACM0 -U true -i -R > /dev/null || return 1
  wait_reenumeration > /dev/null || return 1
}

in_bootloader() {  # the bootloader enumerates as "OpenRB", the sketch as "OpenRB-150"
  [ "$(udevadm info -q property -n /dev/ttyACM0 2>/dev/null | sed -n 's/^ID_MODEL=//p')" = "OpenRB" ]
}

upload_image() {  # file: into the bootloader if needed (the 1200 bps touch erases the sketch's first row), then
                  # erase, write, verify and reset
  if ! in_bootloader; then touch1200; wait_reenumeration > /dev/null || return 1; fi
  $BOSSAC --port=ttyACM0 -U true -e -w -v $1 -R > $B/bossac_last.log 2>&1 || { cat $B/bossac_last.log; return 1; }
  grep -q "Verify successful" $B/bossac_last.log || { cat $B/bossac_last.log; return 1; }
  wait_reenumeration > /dev/null || return 1
  in_bootloader && { echo "still in the bootloader"; return 1; }
  return 0
}

servos_off() {  # leave both servos as found: torque off, speed 0, torque limit 1023
  PYTHONPATH=$BR python3 - <<'PY'
from magpie_control.ax12 import Ax12
Ax12.DEVICENAME = '/dev/ttyACM0'
Ax12.BAUDRATE = 1_000_000
Ax12.connect()
ph, pk = Ax12.portHandler, Ax12.packetHandler
for i in (1, 2):
    pk.write2ByteTxRx(ph, i, 32, 0)
    pk.write2ByteTxRx(ph, i, 34, 1023)
    pk.write1ByteTxRx(ph, i, 24, 0)
    print('id', i, 'position', pk.read2ByteTxRx(ph, i, 36)[0], 'torque_enable', pk.read1ByteTxRx(ph, i, 24)[0],
          'return_delay', pk.read1ByteTxRx(ph, i, 5)[0])
Ax12.disconnect()
PY
}
bus_ro() { run env PYTHONPATH=$BR python3 $BENCH bus --n 2000 --out $R/${1}_bus_rdt0_readonly.json.gz --label "$1, return delay 0, read only"; }

case $1 in
v2)
  echo "=== $(date +%T) state: $(udevadm info -q property -n /dev/ttyACM0 2>/dev/null | sed -n 's/^ID_MODEL=//p')"
  upload_image $FW/bridge_v2.bin || exit 1
  sleep 1
  bus_ro fwv2a
  bus_ro fwv2b
  ;;
calib)
  echo "=== $(date +%T) write, read, restart, read"
  PYTHONPATH=$CAL2 python3 - <<'PY' || exit 1
import time
from magpie_control.dxl_setup import _open_port, calibration
from magpie_control.board_calibration import read_calibration, restart_board
ph, pk = _open_port('/dev/ttyACM0', 1_000_000)
angles = dict(finger1theta_min=86.6, finger1theta_90=148.4, finger1theta_max=168.3,
              finger2theta_min=129.4, finger2theta_90=145.2, finger2theta_max=211.4)
t0 = time.perf_counter()
stored = calibration(ph, pk, angles=angles, finger_ids=(1, 2), label='wxie-pc')
print(f'written, saved and read back in {1e3 * (time.perf_counter() - t0):.1f} ms: {stored}')
reads = []
for _ in range(20):
    t0 = time.perf_counter()
    assert read_calibration(ph, pk) == stored
    reads.append(1e3 * (time.perf_counter() - t0))
reads.sort()
print(f'read_calibration with the rate switches: median {reads[10]:.1f} ms, max {reads[-1]:.1f} ms, n 20; '
      f'port back at {ph.getBaudRate()} baud')
v = pk.read2ByteTxRx(ph, 1, 36)
print(f'servo 1 position at 1 Mbps after the reads: {v[0]} (result {v[1]})')
restart_board(ph, pk)
print('restart sent')
PY
  wait_reenumeration || exit 1
  run env PYTHONPATH=$CAL2 python3 -m magpie_control.dxl_setup calibration --port /dev/ttyACM0
  bus_ro fwv2_after_restart
  echo "=== $(date +%T) node with calibration_from_board, no finger parameters"
  source /opt/ros/humble/setup.bash
  source ~/ws_ctrl/install/setup.bash
  export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
  PYTHONPATH=$CAL2:$PYTHONPATH python3 -c "from magpie_control.gripper_node import main; main()" --ros-args \
    -p auto_detect_port:=false -p port:=/dev/ttyACM0 -p calibration_from_board:=true > $B/node_calib2.log 2>&1 &
  pid=$!
  sleep 8
  for n in finger1theta_min finger1theta_90 finger1theta_max finger2theta_min finger2theta_90 finger2theta_max; do
    echo "$n: $(timeout 10 ros2 param get /gripper_node $n)"
  done
  echo "position: $(timeout 10 ros2 topic echo --once --field position /gripper/state 2>/dev/null | head -n 1)"
  kill -INT $pid; sleep 3; kill -0 $pid 2>/dev/null && kill -TERM $pid; wait $pid 2>/dev/null
  grep -iE "calibration|finger|initialized|warn|error" $B/node_calib2.log | grep -v "rcl_shutdown already called" | head -8
  servos_off
  ;;
force)
  for T in 400 600 800; do
    run env PYTHONPATH=$BR python3 $BENCH track --allow-motion --finger-angles $ANG --speed 0 --torque $T \
      --center 50 --amplitude 20 --steps 0 --freqs 4 --sine-seconds 6 --mark-led \
      --out $R/track_diag_4hz_a20_t${T}_p11.json.gz --label "4 Hz, +-20 mm, speed 0, torque limit $T (phase 11)"
    sleep 5
  done
  servos_off
  ;;
grasp)
  cd ~/magpie_grasp
  run env PYTHONPATH=$PWD/src python3 tests/grasp_hold.py --port /dev/ttyACM0 --finger-angles $ANG \
    --aperture 60 --force 2 --duration 5 --rate 100 --no-prompt --log $R/grasp_hold_noobject_2n.csv
  servos_off
  ;;
stock)
  upload_image $FW/usb_to_dynamixel.ino.bin || exit 1
  sleep 1
  bus_ro fwstock_restored
  ;;
*)
  echo "usage: $0 v2|calib|force|grasp|stock"; exit 2
  ;;
esac
echo "=== $(date +%T) phase11 $1 done"
