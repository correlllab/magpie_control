#!/bin/bash
# Diagnostics for 20261203-ax12_control_bandwidth.html: restarts under 4 Hz, 20 mm tracking, and node CPU time.
B=/home/user/magpie_bw
R=$B/results
ANG="86.6 148.4 168.3 129.4 145.2 211.4"
until grep -q "phase4 done" $B/phase4.log; do sleep 5; done
echo "phase5 starts $(date +%T)"
run() { echo "=== $(date +%T) $*"; "$@"; echo "exit $?"; }
export PYTHONPATH=$B/branch/src
for T in 1023 400; do
  run python3 $B/bench/ax12_bench.py track --allow-motion --finger-angles $ANG --speed 0 --torque $T --center 50 --amplitude 20 --steps 0 --freqs 4 --sine-seconds 6 --mark-led --out $R/track_diag_4hz_a20_t$T.json.gz --label "diagnostic: 4 Hz, 20 mm, torque $T, LED marks restarts"
done
source /opt/ros/humble/setup.bash
source ~/ws_ctrl/install/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
BASE_PYTHONPATH=$PYTHONPATH
PARAMS="-p auto_detect_port:=false -p port:=/dev/ttyACM0 -p finger1theta_min:=86.6 -p finger1theta_90:=148.4 -p finger1theta_max:=168.3 -p finger2theta_min:=129.4 -p finger2theta_90:=145.2 -p finger2theta_max:=211.4"
TCK=$(getconf CLK_TCK)
for code in origin_main branch; do
  export PYTHONPATH=$B/$code/src:${ROS_PYTHONPATH_BASE:-$PYTHONPATH}
  python3 -c "from magpie_control.gripper_node import main; main()" --ros-args $PARAMS > $B/node_cpu_$code.log 2>&1 &
  pid=$!
  sleep 8
  a=$(awk '{print $14+$15}' /proc/$pid/stat); t0=$(date +%s.%N)
  sleep 30
  b=$(awk '{print $14+$15}' /proc/$pid/stat); t1=$(date +%s.%N)
  echo "node_cpu $code ticks $((b - a)) clk_tck $TCK wall $(echo "$t1 - $t0" | bc) cores $(echo "scale=4; ($b - $a) / $TCK / ($t1 - $t0)" | bc)"
  kill -INT $pid; sleep 3; kill -0 $pid 2>/dev/null && kill -TERM $pid; wait $pid 2>/dev/null
  export PYTHONPATH=$BASE_PYTHONPATH
done
export PYTHONPATH=$B/branch/src:$PYTHONPATH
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
    pk.write1ByteTxRx(ph, i, 24, 0)
    pk.write2ByteTxRx(ph, i, 32, 0)
    pk.write2ByteTxRx(ph, i, 34, 1023)
    print('id', i, 'position', pk.read2ByteTxRx(ph, i, 36)[0], 'torque_enable', pk.read1ByteTxRx(ph, i, 24)[0],
          'return_delay', pk.read1ByteTxRx(ph, i, 5)[0], 'led', pk.read1ByteTxRx(ph, i, 25)[0])
Ax12.disconnect()
PY
echo "phase5 done $(date +%T)"
