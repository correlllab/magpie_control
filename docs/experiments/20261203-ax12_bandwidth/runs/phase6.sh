#!/bin/bash
# Idle state rate of the branch node with each executor in ros_check, then which writes enable torque.
B=/home/user/magpie_bw
R=$B/results
until grep -q "phase5 done" $B/phase5.log; do sleep 5; done
echo "phase6 starts $(date +%T)"
source /opt/ros/humble/setup.bash
source ~/ws_ctrl/install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
BASE_PYTHONPATH=$PYTHONPATH
PARAMS="-p auto_detect_port:=false -p port:=/dev/ttyACM0 -p finger1theta_min:=86.6 -p finger1theta_90:=148.4 -p finger1theta_max:=168.3 -p finger2theta_min:=129.4 -p finger2theta_90:=145.2 -p finger2theta_max:=211.4"
export PYTHONPATH=$B/branch/src:$BASE_PYTHONPATH
python3 -c "from magpie_control.gripper_node import main; main()" --ros-args $PARAMS > $B/node_idle_branch.log 2>&1 &
pid=$!
sleep 8
echo "=== $(date +%T) single-threaded"; top -bn1 -o %CPU | sed -n 8,10p
python3 $B/bench/ros_check.py --out $R/ros_branch_idle_single.json.gz --idle-s 30 --single-threaded --label "branch node, idle, SingleThreadedExecutor"
echo "=== $(date +%T) multi-threaded"; top -bn1 -o %CPU | sed -n 8,10p
python3 $B/bench/ros_check.py --out $R/ros_branch_idle_multi.json.gz --idle-s 30 --label "branch node, idle, MultiThreadedExecutor"
kill -INT $pid; sleep 3; kill -0 $pid 2>/dev/null && kill -TERM $pid; wait $pid 2>/dev/null
export PYTHONPATH=$B/branch/src:$BASE_PYTHONPATH
python3 - <<'PY'
import time
from magpie_control.ax12 import Ax12
Ax12.DEVICENAME = '/dev/ttyACM0'
Ax12.BAUDRATE = 1_000_000
Ax12.connect()
ph, pk = Ax12.portHandler, Ax12.packetHandler
te = lambda i: pk.read1ByteTxRx(ph, i, 24)[0]
for i, goal in ((1, 296), (2, 716)):      # back to the open position the gripper was found in
    pk.write2ByteTxRx(ph, i, 32, 100)
    pk.write2ByteTxRx(ph, i, 34, 400)
    pk.write1ByteTxRx(ph, i, 24, 1)
    pk.write2ByteTxRx(ph, i, 30, goal)
time.sleep(2.5)
for i in (1, 2):
    pos = pk.read2ByteTxRx(ph, i, 36)[0]
    pk.write1ByteTxRx(ph, i, 24, 0); a = te(i)
    pk.write2ByteTxRx(ph, i, 32, 0); b = te(i)
    pk.write2ByteTxRx(ph, i, 34, 1023); c = te(i)
    pk.write1ByteTxRx(ph, i, 24, 0); d = te(i)
    pk.write2ByteTxRx(ph, i, 30, pos); e = te(i)
    pk.write1ByteTxRx(ph, i, 24, 0); f = te(i)
    print(f'torque_enable id {i}: after off {a}, after speed write {b}, after torque limit write {c}, '
          f'after off {d}, after goal write {e}, after off {f}; position {pk.read2ByteTxRx(ph, i, 36)[0]}, '
          f'speed {pk.read2ByteTxRx(ph, i, 32)[0]}, torque limit {pk.read2ByteTxRx(ph, i, 34)[0]}, '
          f'return delay {pk.read1ByteTxRx(ph, i, 5)[0]}, led {pk.read1ByteTxRx(ph, i, 25)[0]}')
Ax12.disconnect()
PY
echo "phase6 done $(date +%T)"
