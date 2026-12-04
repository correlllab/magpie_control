#!/bin/bash
# Phase 1 on wxie-pc: branch code at return delay 250.
set -e
cd /tmp
R=$HOME/magpie_bw/results; BENCH=$HOME/magpie_bw/bench/ax12_bench.py
ANG="86.6 148.4 168.3 129.4 145.2 211.4"
B=$HOME/magpie_bw/branch/src
filter() { grep -v -i "succe\|closed\|eflesh\|auto-detect" || true; }
PYTHONPATH=$B python3 $BENCH calls --n 1000 --allow-motion --finger-angles $ANG --out $R/calls_branch_rdt250.json --label "branch, return delay 250" 2>&1 | filter
PYTHONPATH=$B python3 $BENCH loop --rate 100 --duration 60 --finger-angles $ANG --out $R/loop_branch_read_rdt250_100hz.json --label "branch read_state, return delay 250" 2>&1 | filter
PYTHONPATH=$B python3 $BENCH bus --n 2000 --allow-motion --out $R/bus_rdt250_motion.json --label "branch, return delay 250, holding" 2>&1 | filter
