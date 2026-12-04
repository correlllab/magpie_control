#!/bin/bash
# Phase 12 on wxie-pc: the gripper node of #5's head (on #4) with the v2 sketch and its stored calibration 'wxie-pc'.
#   phase12.sh golem   node with launch angles equal to the stored ones; GOLEM's service sequence (golem_sequence.py)
#   phase12.sh swap    node with the H1-2 left gripper's launch angles: the disagreement error; no motion
B=$HOME/magpie_bw
R=$B/results
SRC=$B/pr5/src
ANG_WXIE="-p finger1theta_min:=86.6 -p finger1theta_90:=148.4 -p finger1theta_max:=168.3 -p finger2theta_min:=129.4 -p finger2theta_90:=145.2 -p finger2theta_max:=211.4"
ANG_H12_LEFT="-p finger1theta_min:=87.98 -p finger1theta_90:=144.37 -p finger1theta_max:=170.97 -p finger2theta_min:=136.01 -p finger2theta_90:=162.91 -p finger2theta_max:=211.73"
source /opt/ros/humble/setup.bash
source ~/ws_ctrl/install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1

if fuser /dev/ttyACM0 >/dev/null 2>&1; then echo "another program has /dev/ttyACM0 open"; exit 1; fi

start_node() {  # $1 log file, rest: parameters
  local log=$1; shift
  PYTHONPATH=$SRC:$PYTHONPATH python3 -c "from magpie_control.gripper_node import main; main()" --ros-args \
    -p auto_detect_port:=false -p port:=/dev/ttyACM0 "$@" > $log 2>&1 &
  NODE=$!
  sleep 6
}

stop_node() {
  kill -INT $NODE; sleep 3; kill -0 $NODE 2>/dev/null && kill -TERM $NODE; wait $NODE 2>/dev/null
}

angles() {
  for n in finger1theta_min finger1theta_90 finger1theta_max finger2theta_min finger2theta_90 finger2theta_max; do
    echo "  $n: $(timeout 10 ros2 param get /gripper_node $n)"
  done
}

servos_off() {
  PYTHONPATH=$SRC python3 - <<'PY'
from magpie_control.ax12 import Ax12
Ax12.DEVICENAME = '/dev/ttyACM0'
Ax12.BAUDRATE = 1_000_000
Ax12.connect()
ph, pk = Ax12.portHandler, Ax12.packetHandler
for i in (1, 2):   # as found before phase 11: speed 0, torque limit 1023, torque off
    pk.write2ByteTxRx(ph, i, 32, 0)
    pk.write2ByteTxRx(ph, i, 34, 1023)
    pk.write1ByteTxRx(ph, i, 24, 0)
    print('id', i, 'position', pk.read2ByteTxRx(ph, i, 36)[0], 'torque_enable', pk.read1ByteTxRx(ph, i, 24)[0],
          'torque_limit', pk.read2ByteTxRx(ph, i, 34)[0])
Ax12.disconnect()
PY
}

case $1 in
golem)
  echo "=== $(date +%T) node with the stored angles as launch parameters"
  start_node $B/node_phase12_golem.log $ANG_WXIE
  angles
  python3 $B/golem_sequence.py --ticks 25 --out $R/golem_sequence_p12.json
  stop_node
  grep -iE "calibration|finger angles|initialized|warn|error" $B/node_phase12_golem.log | grep -v "rcl_shutdown already called"
  servos_off
  ;;
swap)
  echo "=== $(date +%T) node with the H1-2 left gripper's launch angles"
  start_node $B/node_phase12_swap.log $ANG_H12_LEFT
  angles
  stop_node
  grep -iE "calibration|finger angles|initialized|warn|error" $B/node_phase12_swap.log | grep -v "rcl_shutdown already called"
  servos_off
  ;;
*)
  echo "usage: $0 golem|swap"; exit 2
  ;;
esac
echo "=== $(date +%T) phase12 $1 done"
