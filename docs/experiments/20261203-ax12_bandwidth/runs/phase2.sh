#!/bin/bash
# Phase 2 on wxie-pc: return delay 0; origin/main and branch.
cd /tmp
R=$HOME/magpie_bw/results; BENCH=$HOME/magpie_bw/bench/ax12_bench.py
ANG="86.6 148.4 168.3 129.4 145.2 211.4"
B=$HOME/magpie_bw/branch/src; M=$HOME/magpie_bw/origin_main/src
filter() { grep -v -i "succe\|closed\|eflesh\|auto-detect" || true; }
run() { echo "=== $(date +%T) $*"; "$@" 2>&1 | filter; }
PYTHONPATH=$B python3 -m magpie_control.dxl_setup timing --port /dev/ttyACM0 --ids 1 2 --set-return-delay 0
run env PYTHONPATH=$B python3 $BENCH bus --n 2000 --allow-motion --out $R/bus_rdt0_motion.json --label "branch, return delay 0, holding"
run env PYTHONPATH=$B python3 $BENCH bus --n 2000 --allow-motion --blocking-reads 0.05 --out $R/bus_rdt0_motion_blocking.json --label "branch, return delay 0, holding, serial timeout 50 ms"
run env PYTHONPATH=$M python3 $BENCH calls --n 1000 --allow-motion --finger-angles $ANG --out $R/calls_main_rdt0.json --label "origin/main f215020, return delay 0"
run env PYTHONPATH=$M python3 $BENCH loop --legacy --rate 100 --duration 60 --finger-angles $ANG --out $R/loop_main_legacy_rdt0_100hz.json --label "origin/main 10-read sequence, return delay 0"
run env PYTHONPATH=$B python3 $BENCH calls --n 1000 --allow-motion --finger-angles $ANG --out $R/calls_branch_rdt0.json --label "branch, return delay 0"
run env PYTHONPATH=$B python3 $BENCH loop --rate 100 --duration 60 --finger-angles $ANG --out $R/loop_branch_read_rdt0_100hz.json --label "branch read_state, return delay 0"
run env PYTHONPATH=$B python3 $BENCH loop --rate 200 --duration 60 --finger-angles $ANG --out $R/loop_branch_read_rdt0_200hz.json --label "branch read_state 200 Hz, return delay 0"
run env PYTHONPATH=$B python3 $BENCH loop --hold --allow-motion --rate 100 --duration 600 --finger-angles $ANG --out $R/loop_branch_hold_rdt0_100hz_600s.json --label "branch read_state + SYNC_WRITE hold, 10 min, return delay 0"
echo "=== $(date +%T) phase2 done"
