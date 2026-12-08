#!/bin/bash
# Runs made by hand on wxie-pc on 2026-12-03 between 12:06 and 12:10 (MST), before the phase scripts.
# Each command was sent over ssh exactly as below. At that time the bench was a module of the branch
# (python3 -m magpie_control.ax12_bench) and also copied to ~/magpie_bw/bench/ax12_bench.py; it is
# ax12_bench.py in this folder now. The .json files were gzipped afterwards.
cd /tmp
R=$HOME/magpie_bw/results
ANG="86.6 148.4 168.3 129.4 145.2 211.4"

# 12:06:58  servo registers at the factory return delay, then the read-only bus timing
PYTHONPATH=$HOME/magpie_bw/branch/src python3 -m magpie_control.ax12_bench info --out $R/info_rdt250.json --label "factory return delay"
PYTHONPATH=$HOME/magpie_bw/branch/src python3 -m magpie_control.ax12_bench bus --n 2000 --out $R/bus_rdt250_readonly.json --label "branch, return delay 250, read-only"

# 12:07:20  the same with a 50 ms serial timeout (reads that block in the driver)
PYTHONPATH=$HOME/magpie_bw/branch/src python3 -m magpie_control.ax12_bench bus --n 2000 --blocking-reads 0.05 --out $R/bus_rdt250_readonly_blocking.json --label "branch, return delay 250, read-only, serial timeout 50 ms"

# 12:08:06  read-only bus timing at return delay 50, 5 and 0 (the servos stay at 0 afterwards)
for rdt in 50 5 0; do
  PYTHONPATH=$HOME/magpie_bw/branch/src python3 -m magpie_control.dxl_setup timing --port /dev/ttyACM0 --ids 1 2 --set-return-delay $rdt
  PYTHONPATH=$HOME/magpie_bw/branch/src python3 -m magpie_control.ax12_bench bus --n 2000 --out $R/bus_rdt${rdt}_readonly.json --label "branch, return delay $rdt, read-only"
done

# 12:08:54  back to the factory return delay; call times of origin/main
PYTHONPATH=$HOME/magpie_bw/branch/src python3 -m magpie_control.dxl_setup timing --port /dev/ttyACM0 --ids 1 2 --set-return-delay 250
PYTHONPATH=$HOME/magpie_bw/origin_main/src python3 $HOME/magpie_bw/bench/ax12_bench.py calls --n 1000 --allow-motion --finger-angles $ANG --out $R/calls_main_rdt250.json --label "origin/main f215020, return delay 250"

# 12:09:42  origin/main's 10-read state sequence in a 100 Hz loop
PYTHONPATH=$HOME/magpie_bw/origin_main/src python3 $HOME/magpie_bw/bench/ax12_bench.py loop --legacy --rate 100 --duration 60 --finger-angles $ANG --out $R/loop_main_legacy_rdt250_100hz.json --label "origin/main f215020, 10-read state sequence, return delay 250"
