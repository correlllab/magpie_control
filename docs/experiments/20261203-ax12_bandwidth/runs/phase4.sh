#!/bin/bash
# ROS checks of gripper_node (origin/main, then the branch) for 20261203-ax12_control_bandwidth.html.
# (no set -u: ROS setup.bash reads unset variables)
B=/home/user/magpie_bw
R=$B/results
until grep -q "phase3 done" $B/phase3.log; do sleep 5; done
echo "phase4 starts $(date +%T)"
source /opt/ros/humble/setup.bash
source ~/ws_ctrl/install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
BASE_PYTHONPATH=$PYTHONPATH
PARAMS="-p auto_detect_port:=false -p port:=/dev/ttyACM0 -p finger1theta_min:=86.6 -p finger1theta_90:=148.4 -p finger1theta_max:=168.3 -p finger2theta_min:=129.4 -p finger2theta_90:=145.2 -p finger2theta_max:=211.4"
check() {  # code dir, output file, ros_check arguments
  local code=$1 out=$2; shift 2
  export PYTHONPATH=$B/$code/src:$BASE_PYTHONPATH
  echo "=== $(date +%T) node $code"
  python3 -c "import magpie_control, sys; print('magpie_control from', magpie_control.__file__)"
  python3 -c "from magpie_control.gripper_node import main; main()" --ros-args $PARAMS > $B/node_$code.log 2>&1 &
  local pid=$!
  sleep 8
  python3 $B/bench/ros_check.py --out $R/$out --label "gripper_node from $code" "$@"
  echo "ros_check exit $?"
  kill -INT $pid; sleep 3; kill -0 $pid 2>/dev/null && kill -TERM $pid; wait $pid 2>/dev/null
  echo "node exit, log tail:"; tail -n 5 $B/node_$code.log
}
check origin_main ros_main.json.gz --idle-s 30 --service --calls 10
check branch ros_branch.json.gz --idle-s 30 --service --calls 10 --stream --freqs 0.5 1 2 4
export PYTHONPATH=$B/branch/src:$BASE_PYTHONPATH
python3 - <<'PY'
import time
from magpie_control.ax12 import Ax12
Ax12.DEVICENAME = '/dev/ttyACM0'
Ax12.BAUDRATE = 1_000_000
Ax12.connect()
ph, pk = Ax12.portHandler, Ax12.packetHandler
for i, goal in ((1, 296), (2, 716)):          # the open position the gripper was found in
    pk.write2ByteTxRx(ph, i, 32, 100)
    pk.write2ByteTxRx(ph, i, 34, 400)
    pk.write1ByteTxRx(ph, i, 24, 1)
    pk.write2ByteTxRx(ph, i, 30, goal)
time.sleep(2.5)
for i in (1, 2):                               # torque off, speed 0, torque limit 1023, as found
    pk.write1ByteTxRx(ph, i, 24, 0)
    pk.write2ByteTxRx(ph, i, 32, 0)
    pk.write2ByteTxRx(ph, i, 34, 1023)
    print('id', i, 'position', pk.read2ByteTxRx(ph, i, 36)[0], 'torque_enable', pk.read1ByteTxRx(ph, i, 24)[0],
          'return_delay', pk.read1ByteTxRx(ph, i, 5)[0])
Ax12.disconnect()
PY
echo "phase4 done $(date +%T)"
