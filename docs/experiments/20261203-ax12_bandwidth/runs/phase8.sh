#!/bin/bash
# ROS checks of the final branch node: default state rate (10 Hz), then state_rate_hz:=100.
B=/home/user/magpie_bw
R=$B/results
echo "phase8 starts $(date +%T)"
source /opt/ros/humble/setup.bash
source ~/ws_ctrl/install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
BASE_PYTHONPATH=$PYTHONPATH
PARAMS="-p auto_detect_port:=false -p port:=/dev/ttyACM0 -p finger1theta_min:=86.6 -p finger1theta_90:=148.4 -p finger1theta_max:=168.3 -p finger2theta_min:=129.4 -p finger2theta_90:=145.2 -p finger2theta_max:=211.4"
export PYTHONPATH=$B/branch/src:$BASE_PYTHONPATH
check() {  # output, extra node parameters, ros_check arguments...
  local out=$1 extra=$2; shift 2
  echo "=== $(date +%T) node branch $extra"
  python3 -c "from magpie_control.gripper_node import main; main()" --ros-args $PARAMS $extra > $B/node_$out.log 2>&1 &
  local pid=$!
  sleep 8
  python3 $B/bench/ros_check.py --out $R/$out.json.gz --single-threaded "$@"
  echo "ros_check exit $?"
  kill -INT $pid; sleep 3; kill -0 $pid 2>/dev/null && kill -TERM $pid; wait $pid 2>/dev/null
  grep -iE "initialized|warn|error" $B/node_$out.log | grep -v "rcl_shutdown already called" | head -5
}
check ros_final_default "" --idle-s 20 --stream --freqs 0.5 1 2 4 --label "final branch node, default state_rate_hz (10)"
check ros_final_100hz "-p state_rate_hz:=100.0" --idle-s 30 --service --calls 10 --stream --freqs 0.5 1 2 4 --label "final branch node, state_rate_hz 100"
python3 - <<'PY'
import time
from magpie_control.ax12 import Ax12
Ax12.DEVICENAME = '/dev/ttyACM0'
Ax12.BAUDRATE = 1_000_000
Ax12.connect()
ph, pk = Ax12.portHandler, Ax12.packetHandler
for i, goal in ((1, 296), (2, 716)):
    pk.write2ByteTxRx(ph, i, 32, 100)
    pk.write2ByteTxRx(ph, i, 34, 400)
    pk.write1ByteTxRx(ph, i, 24, 1)
    pk.write2ByteTxRx(ph, i, 30, goal)
time.sleep(2.5)
for i in (1, 2):
    pk.write2ByteTxRx(ph, i, 32, 0)
    pk.write2ByteTxRx(ph, i, 34, 1023)
    pk.write1ByteTxRx(ph, i, 24, 0)
    print('id', i, 'position', pk.read2ByteTxRx(ph, i, 36)[0], 'torque_enable', pk.read1ByteTxRx(ph, i, 24)[0],
          'return_delay', pk.read1ByteTxRx(ph, i, 5)[0])
Ax12.disconnect()
PY
echo "phase8 done $(date +%T)"
