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
- `default_speed` (int, default: `100`): initial Dynamixel moving speed setting.
- `default_torque` (int, default: `200`): initial Dynamixel torque limit.
- `calibration_from_board` (bool, default: `false`): at startup, take the six finger angles from the table stored on the OpenRB-150 and set the `finger*theta_*` parameters to them (see "Gripper calibration stored on the OpenRB-150").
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
- Rate: 10 Hz
- Fields:
	- `position` (mm)
	- `finger_positions` (mm, `[right, left]`)
	- `force` (N)
	- `temperature` (C)
	- `is_moving` (bool)
	- `contact_detected` (bool)

#### Services

- `/gripper/open` (`std_srvs/srv/Trigger`)
- `/gripper/close` (`std_srvs/srv/Trigger`)
- `/gripper/calibrate` (`std_srvs/srv/Trigger`)
- `/gripper/reset_parameters` (`std_srvs/srv/Trigger`)
- `/gripper/set_force` (`magpie_msgs/srv/SetGripperForce`):
	- request: `max_force` (N)
- `/gripper/set_position` (`magpie_msgs/srv/SetGripperPosition`):
	- request: `position` (mm), `speed` in [0.0, 1.0]
	- response: `actual_position` (mm), `success`, `message`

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

3. Start the node with `-p calibration_from_board:=true`. At startup it reads the table, uses the stored angles in place of the `finger*theta_*` parameters and sets those parameters to them. When the board stores no table, or runs the stock sketch, the node keeps the parameters and logs a warning. The angles in use are read on request:

```bash
ros2 param get /gripper_node finger1theta_min
```

`python -m magpie_control.dxl_setup scan --ports /dev/ttyACM0 --bauds 38400 --id-min 200 --id-max 200` lists the table as model 19783.
`board_calibration.restart_board` restarts the board without erasing anything, which shows that the table survives a restart.
The tests in `tests/test_board_calibration.py` build the table's code for the host with g++ and drive it through the Dynamixel SDK: `python -m pytest tests/test_board_calibration.py`.
