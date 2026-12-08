#!/bin/bash
# Phase 13 on the H1-2's pc4 (unitree-hi-2-pc4), 2026-12-08: main as GOLEM builds it (f215020) and #5's head (0398b32,
# which contains #4) on the robot's two Magpie grippers. FW names the boards' sketch and the servos' return delay in every
# output file: factory (the sketch found on both boards), v2 (6d1ed93 with each gripper's angles stored), v2_rd0 (v2 and
# return delay 0). Each servo's EEPROM is as found unless FW says otherwise.
#   FW=... phase13_h12.sh info              no motion: servo registers, USB device, ID 200 and return delay, both grippers
#   phase13_h12.sh save | restore           record, then put back, both grippers' RAM settings and positions
#   FW=... phase13_h12.sh bus SIDE          no motion: #4's bus benchmark, 2,000 transactions per measurement
#   FW=... phase13_h12.sh calls SIDE        no motion: main's 10-read state sequence and read_state, 300 calls each
#   FW=... phase13_h12.sh golem VER [TICKS] MOTION: GOLEM's h12_grippers.launch.py with VER (main, pr5 or ccd7d26), then GOLEM's
#                                           service sequence (golem_sequence.py) on /left and then on /right
#   FW=... phase13_h12.sh hold VER SIDE     MOTION: the same launch, the sequence on one gripper (object between the pads);
#                                             FORCE=N replaces GOLEM's set_force request of 15 N
#   FW=... phase13_h12.sh swap              #5's node on each port with the other gripper's launch angles; no service call
#   phase13_h12.sh updown VER               the launch alone, started and stopped
# At shutdown both nodes write open_gripper's goals (destroy_node), a move of a few servo units from the saved positions;
# every command that starts a node ends with restore. The nodes run on ROS domain 96 with ROS_LOCALHOST_ONLY=1, so
# nothing on domain 0 sees them.
set -m   # job control: a job started with & in a script otherwise ignores SIGINT, and launch would not stop on Ctrl-C
B=$HOME/magpie_pr_test
R=$B/results
S=$B/scripts
FW=${FW:-v2}
mkdir -p $R
declare -A PORT=(
  [left]=/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_B0935A515157375037202020FF101F14-if00
  [right]=/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_77E78BAE50323952582E3120FF052729-if00
)
declare -A ANG=(   # golem_bringup/launch/h12/h12_grippers.launch.py at GOLEM 38b5dac
  [left]="-p finger1theta_min:=87.98 -p finger1theta_90:=144.37 -p finger1theta_max:=170.97 -p finger2theta_min:=136.01 -p finger2theta_90:=162.91 -p finger2theta_max:=211.73"
  [right]="-p finger1theta_min:=86.51 -p finger1theta_90:=142.31 -p finger1theta_max:=168.91 -p finger2theta_min:=131.67 -p finger2theta_90:=158.57 -p finger2theta_max:=210.26"
)
PR5_SRC=$B/ws_pr5/src/magpie_control/src

# The environment of ~/.bashrc, on a private domain
source /opt/ros/humble/setup.bash
source $HOME/unitree_ros2/cyclonedds_ws/install/setup.bash
source $HOME/GOLEM/core_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1
unset CYCLONEDDS_URI

ports_free() {
  for side in left right; do
    if fuser "$(readlink -f ${PORT[$side]})" >/dev/null 2>&1; then echo "another program has the $side port open"; exit 1; fi
  done
}

use_version() {  # $1 main, or X for the overlay $B/ws_X (pr5: 0398b32, ccd7d26: speed 0 and 50 Hz by default)
  if [ "$1" != main ]; then
    [ -e $B/ws_$1/install/local_setup.bash ] || { echo "no overlay $B/ws_$1"; exit 2; }
    source $B/ws_$1/install/local_setup.bash
  fi
  echo "magpie_control: $(ros2 pkg prefix magpie_control), module $(python3 -c 'import magpie_control.gripper_node as m; print(m.__file__)' 2>/dev/null)"
}

launch_up() {  # $1 log file
  ros2 launch golem_bringup h12_grippers.launch.py > $1 2>&1 &
  LAUNCH=$!
  sleep 8
  grep -E "gripper_node|calibration|Finger|finger|angle|ERROR|WARN" $1 | grep -v "process started" | head -20
}

launch_down() {  # Ctrl-C for launch, which passes SIGINT to each node. On SIGTERM launch exits and leaves the nodes running.
  kill -INT $LAUNCH; for _ in $(seq 30); do kill -0 $LAUNCH 2>/dev/null || break; sleep 0.5; done
  if kill -0 $LAUNCH 2>/dev/null; then
    echo "launch still running after 15 s: SIGTERM to its nodes"; pkill -TERM -P $LAUNCH; sleep 3; kill -TERM $LAUNCH
  fi
  wait $LAUNCH 2>/dev/null
  if pgrep -f "[g]ripper_node --ros-args" >/dev/null; then
    echo "gripper_node still running, stopped with SIGTERM:"; pgrep -af "[g]ripper_node --ros-args"
    pkill -TERM -f "[g]ripper_node --ros-args"; sleep 3
  fi
}

restore_both() {
  for side in left right; do python3 $S/servo_state.py restore ${PORT[$side]} $R/servo_state_$side.json; done
}

case ${1:-} in
info)
  ports_free
  for side in left right; do
    echo "=== $side ${PORT[$side]} -> $(readlink -f ${PORT[$side]})"
    PYTHONPATH=$PR5_SRC python3 $S/ax12_bench.py info --port ${PORT[$side]} --out $R/info_${side}_$FW.json --label "H1-2 $side, $FW"
    python3 - $R/info_${side}_$FW.json <<'PY'
import json, sys
meta = json.load(open(sys.argv[1]))['meta']
print('usb', meta['usb'], 'sdk', meta['dynamixel_sdk'])
for i, t in meta['servos'].items():
    print('id', i, {k: t[k] for k in ('model_number', 'firmware', 'baud_register', 'return_delay', 'cw_angle_limit',
          'ccw_angle_limit', 'max_torque', 'status_return_level', 'alarm_shutdown', 'torque_enable', 'moving_speed',
          'torque_limit', 'cw_compliance_margin', 'cw_compliance_slope', 'punch', 'present_position',
          'present_voltage', 'present_temperature', 'status_error')})
PY
    PYTHONPATH=$PR5_SRC python3 -m magpie_control.dxl_setup timing --port ${PORT[$side]} --ids 1 2
    PYTHONPATH=$PR5_SRC python3 -m magpie_control.dxl_setup calibration --port ${PORT[$side]}
  done
  ;;
save)
  ports_free
  for side in left right; do
    f=$R/servo_state_$side.json
    if [ -e $f ]; then echo "$f exists, kept"; continue; fi
    python3 $S/servo_state.py save ${PORT[$side]} $f
  done
  ;;
restore)
  ports_free
  restore_both
  ;;
bus)
  ports_free
  PYTHONPATH=$PR5_SRC python3 $S/ax12_bench.py bus --port ${PORT[$2]} --n 2000 --out $R/bus_$2_$FW.json --label "H1-2 $2, $FW"
  ;;
calls)
  ports_free
  PYTHONPATH=$PR5_SRC python3 $S/ax12_bench.py calls --port ${PORT[$2]} --n 300 --out $R/calls_$2_$FW.json --label "H1-2 $2, $FW"
  restore_both
  ;;
golem)
  ports_free
  ver=$2; ticks=${3:-25}
  use_version $ver
  echo "=== $(date +%T) GOLEM's gripper launch with $ver, $FW"
  launch_up $R/launch_golem_${ver}_$FW.log
  for side in left right; do
    echo "=== $(date +%T) GOLEM's sequence on /$side"
    python3 $S/golem_sequence.py --ns /$side --ticks $ticks --out $R/golem_${side}_${ver}_$FW.json
  done
  for pid in $(pgrep -f "[g]ripper_node --ros-args"); do   # CPU of each node over 5 s with no service call
    t0=$(awk '{print $14 + $15}' /proc/$pid/stat); sleep 5; t1=$(awk '{print $14 + $15}' /proc/$pid/stat)
    echo "node $pid ($(tr '\0' ' ' < /proc/$pid/cmdline | grep -o '__ns:=/[a-z]*')): $(( (t1 - t0) * 100 / (5 * $(getconf CLK_TCK)) )) % of one core while idle"
  done
  launch_down
  for side in left right; do python3 $S/servo_state.py show ${PORT[$side]}; done   # after open_gripper of the shutdown
  restore_both
  grep -iE "calibration|finger angles|board|error|warn" $R/launch_golem_${ver}_$FW.log | grep -v "rcl_shutdown already called"
  ;;
hold)
  ports_free
  ver=$2; side=$3; ticks=${4:-25}
  use_version $ver
  echo "=== $(date +%T) GOLEM's gripper launch with $ver, $FW"
  force=${FORCE:-15}; tag=${side}_${ver}_${FW}_${force}N
  launch_up $R/launch_hold_$tag.log
  echo "=== $(date +%T) GOLEM's sequence on /$side with an object between the pads, set_force $force N"
  python3 $S/golem_sequence.py --ns /$side --ticks $ticks --force $force --out $R/hold_$tag.json
  launch_down
  python3 $S/servo_state.py show ${PORT[$side]}
  restore_both
  grep -iE "overload|error|warn" $R/launch_hold_$tag.log | grep -v "rcl_shutdown already called"
  ;;
swap)
  ports_free
  use_version pr5
  node_exe=$(ros2 pkg prefix magpie_control)/lib/magpie_control/gripper_node
  for side in left right; do
    other=$([ $side = left ] && echo right || echo left)
    log=$R/node_swap_${side}_$FW.log
    echo "=== $(date +%T) /$side on its own port with the $other gripper's launch angles"
    $node_exe --ros-args -r __ns:=/$side -r __node:=gripper_node -p auto_detect_port:=false -p port:=${PORT[$side]} \
      -p use_eflesh:=false ${ANG[$other]} > $log 2>&1 &
    NODE=$!
    sleep 6
    for n in finger1theta_min finger1theta_90 finger1theta_max finger2theta_min finger2theta_90 finger2theta_max; do
      echo "  $n: $(timeout 15 ros2 param get --no-daemon /$side/gripper_node $n)"
    done
    kill -INT $NODE; wait $NODE
    grep -iE "calibration|finger angles|board|error|warn" $log | grep -vE "rcl_shutdown already called|Axes3D|warnings.warn"
  done
  restore_both
  ;;
updown)
  ports_free
  use_version $2
  launch_up $R/launch_updown_$2_$FW.log
  launch_down
  grep -E "launch\]|process has finished|exit code|Traceback|Error" $R/launch_updown_$2_$FW.log | head -12
  restore_both
  ;;
*)
  sed -n 2,18p $0; exit 2
  ;;
esac
echo "=== $(date +%T) phase13 $* ($FW) done"
