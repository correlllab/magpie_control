#!/bin/bash
# Idle state reception of the branch node's 100 Hz topic by MultiThreadedExecutor subscribers (8 and 2 threads).
B=/home/user/magpie_bw
R=$B/results
echo "phase7 starts $(date +%T)"
source /opt/ros/humble/setup.bash
source ~/ws_ctrl/install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
BASE_PYTHONPATH=$PYTHONPATH
PARAMS="-p auto_detect_port:=false -p port:=/dev/ttyACM0 -p finger1theta_min:=86.6 -p finger1theta_90:=148.4 -p finger1theta_max:=168.3 -p finger2theta_min:=129.4 -p finger2theta_90:=145.2 -p finger2theta_max:=211.4"
export PYTHONPATH=$B/branch/src:$BASE_PYTHONPATH
python3 -c "from magpie_control.gripper_node import main; main()" --ros-args $PARAMS > $B/node_idle_branch2.log 2>&1 &
pid=$!
sleep 8
for th in 8 2; do
  echo "=== $(date +%T) multi-threaded, $th threads"; top -bn1 -o %CPU | sed -n 8,9p
  python3 $B/bench/ros_check.py --out $R/ros_branch_idle_multi$th.json.gz --idle-s 30 --threads $th --label "branch node, idle, MultiThreadedExecutor $th threads"
done
kill -INT $pid; sleep 3; kill -0 $pid 2>/dev/null && kill -TERM $pid; wait $pid 2>/dev/null
python3 - <<'PY'
from magpie_control.ax12 import Ax12
Ax12.DEVICENAME = '/dev/ttyACM0'
Ax12.BAUDRATE = 1_000_000
Ax12.connect()
ph, pk = Ax12.portHandler, Ax12.packetHandler
import time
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
    print('id', i, 'position', pk.read2ByteTxRx(ph, i, 36)[0], 'torque_enable', pk.read1ByteTxRx(ph, i, 24)[0])
Ax12.disconnect()
PY
echo "phase7 done $(date +%T)"
