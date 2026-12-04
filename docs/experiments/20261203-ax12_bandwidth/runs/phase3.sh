#!/bin/bash
set -u
B=/home/user/magpie_bw
R=$B/results
ANG="86.6 148.4 168.3 129.4 145.2 211.4"
export PYTHONPATH=$B/branch/src
run() { echo "=== $(date +%T) $*"; "$@"; echo "exit $?"; }
while pgrep -f "magpie_bw/phase2.sh" > /dev/null; do sleep 5; done
echo "phase2 finished, phase3 starts $(date +%T)"
run python3 $B/bench/ax12_bench.py step --allow-motion --finger-angles $ANG --out $R/step_rdt0.json.gz --label "branch, return delay 0, step sweep"
run python3 $B/bench/ax12_bench.py track --allow-motion --finger-angles $ANG --speed 100 --torque 200 --freqs 0.5 1 2 4 6 8 --out $R/track_s100_t200.json.gz --label "track A: speed 100, torque 200 (legacy defaults)"
run python3 $B/bench/ax12_bench.py track --allow-motion --finger-angles $ANG --speed 0 --torque 1023 --freqs 0.5 1 2 4 6 8 --out $R/track_s0_t1023.json.gz --label "track B: speed 0 (no limit), torque 1023"
run python3 $B/bench/ax12_bench.py track --allow-motion --finger-angles $ANG --speed 0 --torque 200 --freqs 0.5 1 2 4 6 8 --out $R/track_s0_t200.json.gz --label "track C: speed 0, torque 200"
run python3 $B/bench/ax12_bench.py track --allow-motion --finger-angles $ANG --speed 0 --torque 1023 --center 50 --amplitude 20 --freqs 0.5 1 2 4 --out $R/track_s0_t1023_a20.json.gz --label "track D: speed 0, torque 1023, 20 mm amplitude"
run python3 $B/bench/ax12_bench.py squeeze --allow-motion --finger-angles $ANG --reps 1 --squeeze-torques 100 200 --out $R/squeeze_noobject.json.gz --label "squeeze without an object: contact check"
echo "phase3 done $(date +%T)"
