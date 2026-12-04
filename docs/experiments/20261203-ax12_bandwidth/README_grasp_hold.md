# Holding a grasp at a set force with the MAGPIE gripper on wxie-pc

`tests/grasp_hold.py` closes both fingers of the MAGPIE gripper on an object and keeps each finger's force at a
target given in newtons. A loop at 100 Hz reads both AX-12 servos and sends both goal positions. Each servo pushes
harder the further its goal leads its finger, so the force is set by moving the goal. On a simulated bus the script
kept 4 N per finger within 0.4 N.

The script comes from branch `ax12-bandwidth` of correlllab/magpie_control (pull request 4). The repository README
describes it under "Holding a grasp at a set force".

## Terms and units

- **Aperture**: distance between the finger pads in mm, computed from the two servo angles with the gripper's
  linkage model.
- **Servo unit**: one step of the AX-12 position register, 0.29°. Positions, goals and steps are given in servo units.
- **Load**: the AX-12 present load (register 40), 0 to 1023 in steps of about 0.1 % of the servo's maximum torque.
  Bit 10 of the register gives the direction. While a finger moves, the register takes a new value about every
  131 ms (median).
- **Force**: newtons per finger, computed from the load with the quadratic fit `Gripper.load_to_N` in `gripper.py`;
  `Gripper.N_to_load` is its inverse. A load of 216 gives 4 N and 361 gives 8 N. The fit flattens near the top:
  800 gives 15.2 N and 1023 gives 16.1 N. `/gripper/state` reports the same quantity. No force sensor has checked
  the fit on this gripper.
- **Torque limit**: AX-12 register 34, 0 to 1023 on the scale of the load. The servo applies no more torque than this.
- **Loop rate**: control ticks per second. One tick is one READ from each servo and one SYNC_WRITE of both goals.

## Checks before a run

- The board is on USB: `udevadm info -q property -n /dev/ttyACM0 | grep ID_MODEL` prints `ID_MODEL=OpenRB-150`.
  If `/dev/ttyACM0` is missing or the model is `OpenRB`, see "Board recovery".
- Nothing else has the port open: `fuser /dev/ttyACM0` prints nothing. The script opens the serial port itself, so
  stop any gripper node first. Two programs on the port corrupt each other's transactions. The Dynamixel SDK then
  prints `Port is in use!` or `There is no status packet!`, and pyserial raises "device reports readiness to read but
  returned no data".
- The plot window needs wxie-pc's desktop, display `:1`. From an ssh session as `user`, first run
  `export DISPLAY=:1 XAUTHORITY=/run/user/1001/gdm/Xauthority`; the window then opens on wxie-pc's monitor.

## Command

```bash
cd ~/magpie_grasp
PYTHONPATH=$PWD/src python3 tests/grasp_hold.py --port /dev/ttyACM0 \
    --finger-angles 86.6 148.4 168.3 129.4 145.2 211.4 --aperture 60 --force 4 --viewer
```

The six angles are this gripper's calibration in degrees, in the order finger1theta_min, _90, _max,
finger2theta_min, _90, _max. They come from `config/robot.yaml` of the cleanup_v2 branch (2026-11-18).
`PYTHONPATH=$PWD/src` makes Python import the branch's `magpie_control` from this clone. For an unattended run of
10 s with a log, replace `--viewer` with `--duration 10 --no-prompt --log run.csv`.

## Sequence of a run

1. The script sets each servo's speed to 0, which is no speed limit, writes the torque limit and turns the torque on.
   By default the torque limit is 1.5 times the target load plus 50, which is 373 for `--force 4`.
2. The fingers move to `--aperture`. The script then waits for Enter so that the object can be placed between the
   pads; `--no-prompt` skips the wait.
3. Each finger's goal advances 0.5 servo units per tick, about 15° per second at 100 Hz. Contact is detected when the
   finger lags its goal by 5 units or its load passes half the target.
4. After contact a goal moves only when its servo's load register shows a new value, or after 131 ms without one.
   It closes by 0.02 servo units per load unit below the target, at most 4 units, and opens by the same rule when the
   load is above the target. A goal stays inside the finger's calibrated range and never leads the finger by more
   than 40 units.
5. Once a second the terminal prints the time, both forces, the aperture, the loop rate and the overload count.
6. Ctrl-C, a kill or the end of `--duration` opens the fingers to `--aperture` again, and a summary is printed.
   With `--viewer` the script exits when the plot window is closed.

The summary gives:

- the number of ticks, the loop rate and the late ticks (ticks that started after their scheduled time);
- the bus time per tick, median and maximum;
- the mean force of each finger and its standard deviation over the second half of the run, with the target;
- the time at which both fingers first reached 80 % of the target, the overload count and the failed reads;
- the number of goal steps made on new load values.

## Live plot

`--viewer` starts a second process that plots the last 20 s (`--window`) in three panels on one time axis:

- the force of each finger, left in blue and right in red, and the target as a dashed line;
- the measured aperture in black and the aperture of the goals sent in grey;
- the loop rate over the last 25 ticks.

The loop rate panel shows how often positions are read and goals are sent, 100 times a second by default. After
contact a goal moves only on a new load value, about 7.6 times a second while the finger moves.

## Options

| Option | Default | Meaning |
|---|---|---|
| `--aperture` | required | opening before and after the grasp, mm |
| `--force` | required | target force of each finger, N, below 16.1 N |
| `--duration` | 0 | seconds of the grasp; 0 runs until Ctrl-C |
| `--rate` | 100 | loop rate, Hz |
| `--speed` | 0 | AX-12 moving speed; 0 is no speed limit |
| `--torque-limit` | 1.5 × target load + 50, at most 1023 | AX-12 torque limit |
| `--gain` | 0.02 | goal step per load unit of error, servo units |
| `--max-step` | 4 | largest goal step per new load value, servo units |
| `--approach-step` | 0.5 | goal step per tick before contact, servo units |
| `--contact-lead` | 5 | lag of a finger behind its goal that counts as contact, servo units |
| `--max-lead` | 40 | largest lead of a goal over its finger, servo units |
| `--no-prompt` | off | grasp without waiting for Enter |
| `--viewer` | off | live plot in a second process |
| `--window` | 20 | seconds shown in the plot |
| `--log` | none | CSV file with one row per tick: positions, goals, raw loads, forces, aperture, error bytes, bus time |

## Overloads and the servo supply

Register 18 (alarm shutdown) is 36 on both servos, a value that includes the overload bit. A servo whose load
reaches its torque limit therefore reports an overload and turns its torque off. When the overload bit (0x20)
appears in the error byte of a servo's status packet, the script writes the torque limit again. It then restarts
both goals from the fingers' positions, and the summary counts the overload.

At a higher torque limit the servos draw more current from the supply. During a 4 Hz, ±20 mm sine at torque limit
1023 the servos reported a supply voltage as low as 7.1 V, and servo 1 restarted. At 400 the reported voltage stayed
at or above 11.3 V.

## Read and write calls under the loop

`Gripper.read_state()` reads 11 bytes from each servo in one READ: position, speed, load, voltage, temperature and
the moving flag. Reading both servos takes 1.5 ms (median) at return delay 0. `Gripper.command_positions()` and
`Gripper.command_aperture()` send both goals in one SYNC_WRITE, which has no reply. A call takes 0.33 to 0.46 ms
(median). A 100 Hz loop of these calls ran for 10 minutes on this gripper with 0 missed periods and 0 failed
transactions. The gripper node builds `/gripper/state` from `read_state()` at `state_rate_hz` (default 10 Hz). Each
value published on `/gripper/command_aperture` (`std_msgs/Float64`, mm) is sent to the servos as one SYNC_WRITE.

## State of this gripper

The return delay (EEPROM register 5) of both servos has been 0 since 2026-12-03. The factory value 250 means
500 µs, and at 250 a read of both servos takes 3.5 ms. To restore the factory value:

```bash
PYTHONPATH=~/magpie_grasp/src python3 -m magpie_control.dxl_setup timing --port /dev/ttyACM0 --ids 1 2 --set-return-delay 250
```

## Board recovery

On 2026-12-03 at 14:20 the board's USB stopped answering after an upload reset. An upload reset is the open and
close of the port at 1200 baud that the Arduino IDE sends before each upload; on that day it hung the board's USB
once in about 20 tries. Press the board's reset button, or unplug its USB cable and the servo supply for a few
seconds. After this hang the board starts in its bootloader and shows `ID_MODEL=OpenRB`, because the upload reset
erased the start of the sketch. Put the stock bridge sketch back with:

```bash
~/magpie_bw/fw/bossac --port=ttyACM0 -U true -e -w -v ~/magpie_bw/fw/usb_to_dynamixel.ino.bin -R
```

`udevadm info -q property -n /dev/ttyACM0 | grep ID_MODEL` then prints `ID_MODEL=OpenRB-150`.

## Files

- `~/magpie_grasp`: clone of correlllab/magpie_control at branch `ax12-bandwidth`. `git -C ~/magpie_grasp pull
  --ff-only` updates it.
- `tests/grasp_hold.py` and its tests in `tests/test_grasp_hold.py`. With `PYTHONPATH=$PWD/src`,
  `python3 -m pytest tests/test_grasp_hold.py tests/test_ax12_streaming.py` runs 21 tests against a simulated bus.
- `docs/experiments/20261203-ax12_bandwidth/20261203-ax12_control_bandwidth.html`: the measurements behind the
  numbers above. Open it in a browser.
