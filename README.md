# magpie_control
breakout of submodule for ur5 and gripper control using the MAGPIE interface.

# Installation
To install `magpie_control` in a python environment, run the following commands once your environment is active:

```bash
git clone https://github.com/correlllab/magpie_control.git #clone this repository
cd magpie_control #enter the repo
pip install . --user #install magpie_control
```

Test out the functionality!

```bash
python3.10
import magpie_control

```

## ROS2 Gripper Node: Run and Control

If you see:

```bash
ros2 run magpie_control gripper_node
No executable found
```

the package is usually not built/sourced in your ROS2 workspace yet (or you are in a different shell that is not sourced).

If you see:

```bash
ModuleNotFoundError: No module named 'magpie_msgs'
```

`magpie_msgs` was not available in the current shell environment. Build both packages and source the workspace-wide setup file (not only a single package local setup).

### 1. Build and source from workspace root

From your ROS2 workspace root (example: `~/ws_ctrl`):

```bash
cd ~/ws_ctrl
colcon build --packages-select magpie_msgs magpie_control
source install/setup.bash
```

Optional sanity check:

```bash
ros2 pkg executables magpie_control
```

You should see at least:

- `magpie_control gripper_node`
- `magpie_control ft_sensor_node`
- `magpie_control tactile_sensor_node`

### 2. Run the gripper node

```bash
ros2 run magpie_control gripper_node
```

You can override parameters at startup:

```bash
ros2 run magpie_control gripper_node --ros-args \
	-p auto_detect_port:=true \
	-p port:=/dev/ttyUSB0 \
	-p default_speed:=100 \
	-p default_torque:=200
```

### 3. Control the gripper with ROS services

Open gripper:

```bash
ros2 service call /gripper/open std_srvs/srv/Trigger "{}"
```

Close gripper:

```bash
ros2 service call /gripper/close std_srvs/srv/Trigger "{}"
```

Set aperture/position (millimeters):

```bash
ros2 service call /gripper/set_position magpie_msgs/srv/SetGripperPosition "{position: 40.0, speed: 0.5}"
```

Set force limit (N):

```bash
ros2 service call /gripper/set_force magpie_msgs/srv/SetGripperForce "{max_force: 8.0}"
```

Calibrate:

```bash
ros2 service call /gripper/calibrate std_srvs/srv/Trigger "{}"
```

Reset parameters (torque, speed, compliance, and open pose):

```bash
ros2 service call /gripper/reset_parameters std_srvs/srv/Trigger "{}"
```

Monitor state:

```bash
ros2 topic echo /gripper/state
```

### 4. Full Gripper Node API (Units and Interfaces)

All gripper aperture/position values are in **millimeters (mm)**.

#### Node executable

```bash
ros2 run magpie_control gripper_node
```

#### Startup parameters

- `auto_detect_port` (bool, default: `true`): auto-discover Dynamixel serial device.
- `port` (string, default: `/dev/ttyUSB0`): explicit serial device when auto-detect is disabled.
- `use_eflesh` (bool, default: `false`): enable eflesh sensor initialization.
- `default_speed` (int, default: `0`): Dynamixel moving speed at startup and after `reset_parameters` and
  `reset_overload`. 0 turns the servos' speed control off, so each move runs at the servo's top speed; the earlier
  default, 100, is about 11 rpm. At speed 0 and torque limit 600, a 4 Hz, 20 mm sine kept the supply at or above
  11.0 V on the bench, and at 800 it fell to 7.2 V.
- `default_torque` (int, default: `600`): Dynamixel torque limit at startup and after `reset_parameters`. 600 gives
  12.8 N per finger by `Gripper.load_to_N`; the earlier default, 200, gave 3.5 N. `set_force` replaces it.
- `state_rate_hz` (float, default: `50.0`): rate of `/gripper/state`; it was 10 Hz before. The node sustains
  `100.0`; check first that your subscribers keep up (Python subscribers spinning a `MultiThreadedExecutor` fell
  behind a 100 Hz topic).
- `calibration_from_board` (bool, default: `true`): at startup, read the six finger angles stored on the OpenRB-150.
  Stored angles take priority over the `finger*theta_*` parameters, which are then set to them; without a stored
  table, as with the stock bridge firmware, the parameters are used (see "Gripper calibration stored on the OpenRB-150").
- `calibration_tolerance_deg` (float, default: `0.5`): stored and launch angles that differ by more than this are
  logged as an error.
- `board_calibration_id` (int, default: `200`): Dynamixel ID of that table at 38,400 baud.

Example startup with parameters:

```bash
ros2 run magpie_control gripper_node --ros-args \
	-p auto_detect_port:=false \
	-p port:=/dev/ttyUSB0 \
	-p use_eflesh:=false \
	-p default_speed:=120 \
	-p default_torque:=220
```

#### Published topic

- Topic: `/gripper/state`
- Type: `magpie_msgs/msg/GripperState`
- Rate: `state_rate_hz` (50 Hz by default, up to 100 Hz). Each message comes from one read of each servo.
- Fields:
	- `position` (mm)
	- `finger_positions` (mm, `[right, left]`)
	- `force` (N)
	- `temperature` (C)
	- `is_moving` (bool): true while either servo reports that it is moving
	- `contact_detected` (bool)

#### Subscribed topic

- Topic: `/gripper/command_aperture`
- Type: `std_msgs/msg/Float64`, aperture in mm
- Each value is sent to both servos on arrival in one SYNC_WRITE packet, without waiting for the fingers to arrive,
  so goals can be streamed at 100 Hz whatever `state_rate_hz` is. Values are clamped to 0-106 mm and to the calibrated
  finger range. The services below still work as before.

```bash
ros2 topic pub -r 50 /gripper/command_aperture std_msgs/msg/Float64 "{data: 60.0}"
```

From Python, without ROS:

```python
state = gripper.read_state()     # both servos, two bus transactions: aperture (mm), force (N), raw registers
gripper.command_aperture(55.0)   # one SYNC_WRITE packet; returns without waiting for the motion
```

#### Holding a grasp at a set force

`tests/grasp_hold.py` opens the gripper to an aperture, then closes each finger until its load reaches the load that
`Gripper.N_to_load` gives for the target force (N per finger, the force that `/gripper/state` reports). A 100 Hz loop of
`read_state()` and `command_positions()` keeps it there. The AX-12's load register changes only about every 131 ms, so
after contact the goal moves once per new load value. The torque limit, by default 1.5 times the target load plus 50,
caps the force if the loop overshoots. Ctrl-C, or the end of `--duration`, opens the fingers to the starting aperture
again. With `--viewer` a second window plots the force of each finger, the aperture and the loop rate. Stop the
gripper node first; the script opens the serial port itself.

```bash
python3 tests/grasp_hold.py --port /dev/ttyACM0 \
	--finger-angles 86.6 148.4 168.3 129.4 145.2 211.4 --aperture 60 --force 4 --viewer
```

#### Services

- `/gripper/open` (`std_srvs/srv/Trigger`): both goals in one SYNC_WRITE packet; returns without waiting for the motion
- `/gripper/close` (`std_srvs/srv/Trigger`): as `open`
- `/gripper/calibrate` (`std_srvs/srv/Trigger`)
- `/gripper/reset_parameters` (`std_srvs/srv/Trigger`): `default_torque`, `default_speed` and compliance, then open
- `/gripper/reset_overload` (`std_srvs/srv/Trigger`): as `reset_parameters`, but the torque limit goes back to the last one
  set with `set_force` and the fingers stay where they are
- `/gripper/set_force` (`magpie_msgs/srv/SetGripperForce`):
	- request: `max_force` (N). Each finger's torque limit is the load that `Gripper.N_to_load` gives for half of
	  `max_force` (0.15 to 16.1 N per finger): 8 N gives 215 and 15 N gives 341. Before this change the limit was
	  10 times `max_force` (15 N gave 150).
- `/gripper/set_position` (`magpie_msgs/srv/SetGripperPosition`):
	- request: `position` (mm), `speed` in [0.0, 1.0]
	- response: `actual_position` (mm), `success`, `message`
	- Both goals go out in one SYNC_WRITE packet. The call returns when the fingers reach the goal or have stopped
	  against an object for 0.1 s, at the latest after the fixed wait of earlier versions (11 ms per servo unit of travel).

#### Tests of the node

`tests/test_gripper_node.py` starts the node with the real `Gripper` and `Ax12` classes over a simulated bus and
calls its services and topics as GOLEM's `golem_skills` does: `set_position` with speed 1.0, `set_force` before
`close`, and `reset_overload` then `close` after a simulated overload, each within GOLEM's timeout of 0.15 s. It
checks the responses and the packets on the bus. It needs the sourced workspace and is skipped without it:

```bash
source /opt/ros/humble/setup.bash && source ~/ws_ctrl/install/setup.bash
python3 -m pytest tests/test_ax12_streaming.py tests/test_grasp_hold.py tests/test_gripper_node.py \
	-p no:launch_testing -p no:launch_ros
```

#### Action

- `/gripper/deligrasp` (`magpie_msgs/action/DeliGrasp`)
- goal params (`magpie_msgs/msg/DeliGraspParams`):
	- `goal_aperture` (mm)
	- `initial_force` (N)
	- `additional_closure` (mm)
	- `additional_force` (N)
	- `complete_grasp` (bool)
- result:
	- `final_aperture` (mm)
	- `final_force` (N)
	- `force_log` (N samples)

Example action call:

```bash
ros2 action send_goal /gripper/deligrasp magpie_msgs/action/DeliGrasp \
"{params: {goal_aperture: 35.0, initial_force: 1.5, additional_closure: 1.0, additional_force: 0.2, complete_grasp: true}}"
```

### 5. Common ROS2 troubleshooting

- Make sure your ROS distro is sourced before workspace setup:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_ctrl/install/setup.bash
```

- Avoid sourcing only one package setup (for example `install/magpie_control/local_setup.bash`) when running `gripper_node`; that can omit runtime dependencies such as `magpie_msgs`.

- Verify package visibility:

```bash
ros2 pkg list | grep magpie_control
```

- If executables are still missing, rebuild cleanly:

```bash
cd ~/ws_ctrl
rm -rf build/magpie_control install/magpie_control log
colcon build --packages-select magpie_control
source install/setup.bash
```

## Bring Up Fresh Dynamixel Motors

This repo includes a small CLI utility to find and configure new AX-12 motors.

1. Scan for motors on likely serial ports:

```bash
python -m magpie_control.dxl_setup scan --id-max 30
```

2. If two brand-new motors are attached at once (both default to ID 1), unplug one first.
Leave one motor as ID 1, then plug in the other motor by itself and change it to ID 2:

```bash
python -m magpie_control.dxl_setup set-id --port /dev/ttyACM0 --baud 1000000 --current-id 1 --new-id 2
```

3. Optional: set baudrate (e.g., to keep everything at 1,000,000):

```bash
python -m magpie_control.dxl_setup set-baud --port /dev/ttyACM0 --baud 57600 --id 2 --new-baud 1000000
```

4. Rescan and verify both IDs are visible at 1,000,000:

```bash
python -m magpie_control.dxl_setup scan --ports /dev/ttyACM0 --bauds 1000000 --id-max 10
```

5. Optional: set the return delay to 0. Each servo then answers a read at once instead of after the factory 500 us,
which cuts a state read of both servos from about 3.5 ms to 1.5 ms. The value is stored in EEPROM;
`--set-return-delay 250` restores the factory value. Without `--set-return-delay` the command only prints the values.

```bash
python -m magpie_control.dxl_setup timing --port /dev/ttyACM0 --ids 1 2 --set-return-delay 0
```

## Gripper calibration stored on the OpenRB-150

The six finger angles of a gripper (`finger1theta_min`, `finger1theta_90`, `finger1theta_max`, `finger2theta_min`, `finger2theta_90`, `finger2theta_max`, in degrees) can be stored on its OpenRB-150, so that they stay with the gripper when it moves to another computer or robot.
The sketch in `firmware/openrb_gripper_bridge` passes the bytes between USB and the servo bus with the code of the stock `usb_to_dynamixel` example.
While the host keeps the USB serial port at 38,400 baud, a rate the servo bus does not use, the sketch answers Dynamixel Protocol 1.0 PING, READ and WRITE at ID 200 from a 64-byte table kept in the last row of the board's flash, and the servo bus receives nothing.
`magpie_control.board_calibration` switches the port to 38,400 baud for each read or write of the table and back to the servo bus's rate.

1. Upload the sketch with the Arduino IDE: board OpenRB-150 (board package OpenRB-150 0.2.1), library Dynamixel2Arduino 0.8.1. Uploading erases the stored table; a restart or a power cycle keeps it.

2. With the gripper node stopped, write the angles; two decimals are kept. The example values are those of the left gripper of the H1-2:

```bash
python -m magpie_control.dxl_setup calibration --port /dev/ttyACM0 --label "h12 left" --set \
	finger1theta_min=87.98 finger1theta_90=144.37 finger1theta_max=170.97 \
	finger2theta_min=136.01 finger2theta_90=162.91 finger2theta_max=211.73
```

Without `--set` the command prints the stored table. A `--set` with fewer names changes only those angles, and `--erase` clears the table.

3. Start the node as before, with or without the `finger*theta_*` parameters. At startup it reads the table, uses the stored angles in place of the parameters and sets the parameters to them. When the board stores no table, or runs the stock sketch, the node uses the parameters and logs this at info level; with the stock sketch nothing answers at ID 200, and the node waits for the Dynamixel SDK's packet timeout first. `-p calibration_from_board:=false` skips the read.
When the launch file sets the angles as well, the node compares the two. Each angle that differs by more than `calibration_tolerance_deg` is named in one error message, which also says when the launch file gives each finger the other finger's angles. A launch file that names another gripper's port or angles, a swap, gives this error. The node then uses the stored angles. The angles in use are read on request:

```bash
ros2 param get /gripper_node finger1theta_min
```

`python -m magpie_control.dxl_setup scan --ports /dev/ttyACM0 --bauds 38400 --id-min 200 --id-max 200` lists the table as model 19783.
`board_calibration.restart_board` restarts the board without erasing anything, which shows that the table survives a restart.
The tests in `tests/test_board_calibration.py` build the table's code for the host with g++ and drive it through the Dynamixel SDK: `python -m pytest tests/test_board_calibration.py`.
