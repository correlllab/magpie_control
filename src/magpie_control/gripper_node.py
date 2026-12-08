"""
Gripper ROS2 Node - Wraps existing Gripper class for ROS control
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionServer
from std_msgs.msg import Float64
from std_srvs.srv import Trigger
try:
    from magpie_msgs.srv import SetGripperPosition, SetGripperForce
    from magpie_msgs.msg import GripperState, DeliGraspParams
    from magpie_msgs.action import DeliGrasp
except ModuleNotFoundError as exc:
    if exc.name == 'magpie_msgs':
        raise ModuleNotFoundError(
            "magpie_msgs is not available in this shell. Rebuild and source your workspace: "
            "source /opt/ros/humble/setup.bash && source ~/ws_ctrl/install/setup.bash"
        ) from exc
    raise

# Import existing gripper class
from magpie_control.ax12 import Ax12
from magpie_control.board_calibration import (
    ANGLE_NAMES, BOARD_ID, BoardCalibrationError, angle_differences, fingers_exchanged,
    read_calibration)
from magpie_control.gripper import Gripper


# Defaults of the finger angle parameters (degrees): the historical values of the Gripper class.
DEFAULT_FINGER_ANGLES = {
    'finger1theta_min': 85.0, 'finger1theta_max': 176.0, 'finger1theta_90': 150.0,
    'finger2theta_min': 218.0, 'finger2theta_max': 304.0, 'finger2theta_90': 245.0,
}


class GripperNode(Node):
    """ROS2 node wrapping Gripper class for control"""

    def __init__(self):
        super().__init__('gripper_node')

        # Declare parameters
        self.declare_parameter('auto_detect_port', True)
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('use_eflesh', False)
        # Moving speed at startup and after reset_parameters and reset_overload. 0 turns the
        # servos' speed control off, so each move runs at the servo's top speed; 100, the earlier
        # default, is about 11 rpm. At speed 0 and torque limit 600 a 4 Hz, 20 mm sine kept the
        # supply at or above 11.0 V on the bench; at 800 it fell to 7.2 V.
        self.declare_parameter('default_speed', 0)
        # Torque limit at startup and after reset_parameters: 600 gives 12.8 N per finger by
        # Gripper.load_to_N (200, the earlier default, gave 3.5 N). set_force replaces it.
        self.declare_parameter('default_torque', 600)
        # Rate of the state timer, which reads both servos and publishes gripper/state; 10 Hz
        # before. The node sustains 100 Hz, but on the bench Python subscribers that spin a
        # MultiThreadedExecutor received only 47 to 99 Hz of a 100 Hz topic.
        self.declare_parameter('state_rate_hz', 50.0)

        # Per-gripper finger angle limits (degrees). Floats so per-gripper
        # calibration can use sub-degree precision. Defaults match the
        # historical hardcoded values in the Gripper class.
        for name, degrees in DEFAULT_FINGER_ANGLES.items():
            self.declare_parameter(name, degrees)
        # At startup the node reads the calibration table on the gripper's OpenRB-150
        # (firmware/openrb_gripper_bridge) at ID board_calibration_id. Angles stored there take
        # priority over the six parameters above, which are then set to them; without a stored
        # table, as with the stock bridge firmware, the parameters are used. Angles given both
        # ways that differ by more than calibration_tolerance_deg are logged as an error.
        self.declare_parameter('calibration_from_board', True)
        self.declare_parameter('board_calibration_id', BOARD_ID)
        self.declare_parameter('calibration_tolerance_deg', 0.5)

        # Get parameters
        auto_detect = self.get_parameter('auto_detect_port').value
        port = None if auto_detect else self.get_parameter('port').value
        use_eflesh = self.get_parameter('use_eflesh').value

        # Initialize gripper
        try:
            self.get_logger().info('Initializing gripper...')
            self.gripper = Gripper(
                servoport=port,
                debug=False,
                use_eflesh=use_eflesh,
                finger1theta_min=self.get_parameter('finger1theta_min').value,
                finger1theta_max=self.get_parameter('finger1theta_max').value,
                finger1theta_90=self.get_parameter('finger1theta_90').value,
                finger2theta_min=self.get_parameter('finger2theta_min').value,
                finger2theta_max=self.get_parameter('finger2theta_max').value,
                finger2theta_90=self.get_parameter('finger2theta_90').value,
            )

            # Set default parameters
            default_speed = self.get_parameter('default_speed').value
            default_torque = self.get_parameter('default_torque').value
            # reset_parameters and reset_overload write these defaults again.
            self.gripper.default_parameters['speed'] = default_speed
            self.gripper.default_parameters['torque'] = default_torque
            self.gripper.set_speed(default_speed)
            self.gripper.set_torque(default_torque)

            if self.get_parameter('calibration_from_board').value:
                self.load_board_calibration()

            self.get_logger().info('Gripper initialized successfully')
        except Exception as e:
            self.get_logger().error(f'Failed to initialize gripper: {e}')
            raise

        # Create services
        self.srv_open = self.create_service(
            Trigger, 'gripper/open', self.open_callback)
        self.srv_close = self.create_service(
            Trigger, 'gripper/close', self.close_callback)
        self.srv_set_position = self.create_service(
            SetGripperPosition, 'gripper/set_position', self.set_position_callback)
        self.srv_set_force = self.create_service(
            SetGripperForce, 'gripper/set_force', self.set_force_callback)
        self.srv_calibrate = self.create_service(
            Trigger, 'gripper/calibrate', self.calibrate_callback)
        self.srv_reset_parameters = self.create_service(
            Trigger, 'gripper/reset_parameters', self.reset_parameters_callback)
        self.srv_reset_overload = self.create_service(
            Trigger, 'gripper/reset_overload', self.reset_overload_callback)

        # Create action server for DeliGrasp
        self.action_server = ActionServer(
            self,
            DeliGrasp,
            'gripper/deligrasp',
            self.deligrasp_execute_callback
        )

        # Create publisher for gripper state
        self.pub_state = self.create_publisher(GripperState, 'gripper/state', 10)

        # Streamed aperture goals (mm), each sent on arrival in one SYNC_WRITE packet.
        # Queue depth 1: after a long service call only the newest goal is sent.
        self.sub_command_aperture = self.create_subscription(
            Float64, 'gripper/command_aperture', self.command_aperture_callback, 1)

        # Create timer for publishing state
        state_rate_hz = float(self.get_parameter('state_rate_hz').value)
        self.timer = self.create_timer(1.0 / state_rate_hz, self.publish_state)

        self.get_logger().info(f'Gripper Node initialized, state at {state_rate_hz:.0f} Hz')

    def command_aperture_callback(self, msg):
        """Send a streamed goal aperture (mm) to both servos without waiting for the motion."""
        if not math.isfinite(msg.data):
            return
        try:
            self.gripper.command_aperture(float(msg.data), finger='both')
        except Exception as e:
            self.get_logger().warning(f'Error sending aperture goal: {e}', throttle_duration_sec=1.0)

    def publish_state(self):
        """Read both servos (two block reads) and publish the state."""
        try:
            state = self.gripper.read_state()
            msg = GripperState()
            msg.position = float(state['aperture'])
            msg.force = float(state['force'])
            msg.temperature = float((state['temperature_left'] + state['temperature_right']) / 2.0)
            msg.is_moving = bool(state['moving'])
            msg.contact_detected = False  # TODO: implement contact detection

            # Individual finger positions in millimeters, [right, left].
            msg.finger_positions = [float(state['aperture_right']), float(state['aperture_left'])]

            self.pub_state.publish(msg)
        except Exception as e:
            self.get_logger().warning(f'Error publishing gripper state: {e}', throttle_duration_sec=1.0)

    def open_callback(self, request, response):
        """Service callback to open gripper"""
        try:
            self.get_logger().info('Opening gripper...')
            self.gripper.open_gripper()
            response.success = True
            response.message = 'Gripper opened successfully'
        except Exception as e:
            response.success = False
            response.message = f'Failed to open gripper: {str(e)}'
            self.get_logger().error(response.message)

        return response

    def close_callback(self, request, response):
        """Service callback to close gripper"""
        try:
            self.get_logger().debug('Closing gripper...')
            self.gripper.close_gripper()
            response.success = True
            response.message = 'Gripper closed successfully'
        except Exception as e:
            response.success = False
            response.message = f'Failed to close gripper: {str(e)}'
            self.get_logger().error(response.message)

        return response

    def set_position_callback(self, request, response):
        """Service callback to set gripper position"""
        try:
            target_mm = request.position

            # Optional per-request speed scaling from [0.0, 1.0] to Dynamixel units.
            if request.speed > 0.0:
                speed_bits = int(min(max(request.speed, 0.0), 1.0) * 1023)
                speed_bits = max(speed_bits, 1)
                self.gripper.set_speed(speed_bits)

            self.get_logger().info(f'Setting gripper position to {target_mm:.2f} mm')
            self.gripper.set_goal_aperture(target_mm, finger='both', record_load=False)

            # Get actual position
            actual_mm = self.gripper.get_aperture()
            response.actual_position = actual_mm
            response.success = True
            response.message = f'Gripper position set to {actual_mm:.2f} mm'
        except Exception as e:
            response.success = False
            response.message = f'Failed to set position: {str(e)}'
            response.actual_position = 0.0
            self.get_logger().error(response.message)

        return response

    def set_force_callback(self, request, response):
        """Service callback to set gripper force limit"""
        try:
            # Gripper.set_force: each finger's torque limit is the load that N_to_load gives for
            # half of max_force (0.15 to 16.1 N per finger). reset_overload restores this limit.
            self.gripper.set_force(float(request.max_force))
            torque = self.gripper.torque

            self.get_logger().info(f'Setting gripper force limit to {request.max_force:.2f} N (torque={torque})')

            response.success = True
            response.message = f'Force limit set to {request.max_force:.2f} N'
        except Exception as e:
            response.success = False
            response.message = f'Failed to set force: {str(e)}'
            self.get_logger().error(response.message)

        return response

    def calibrate_callback(self, request, response):
        """Service callback to calibrate gripper"""
        try:
            self.get_logger().info('Calibrating gripper...')
            # Open fully then close to reset
            self.gripper.open_gripper()
            rclpy.spin_once(self, timeout_sec=2.0)
            self.gripper.close_gripper()

            response.success = True
            response.message = 'Gripper calibrated successfully'
        except Exception as e:
            response.success = False
            response.message = f'Failed to calibrate: {str(e)}'
            self.get_logger().error(response.message)

        return response

    def reset_parameters_callback(self, request, response):
        """Service callback to reset gripper parameters to defaults"""
        try:
            self.get_logger().info('Resetting gripper parameters...')
            self.gripper.reset_parameters()
            response.success = True
            response.message = 'Gripper parameters reset successfully'
        except Exception as e:
            response.success = False
            response.message = f'Failed to reset parameters: {str(e)}'
            self.get_logger().error(response.message)

        return response

    def reset_overload_callback(self, request, response):
        """Service callback to reset gripper parameters without opening the gripper"""
        try:
            self.get_logger().debug('Resetting gripper overload (no open)...')
            self.gripper.reset_overload()
            response.success = True
            response.message = 'Gripper overload reset successfully'
        except Exception as e:
            response.success = False
            response.message = f'Failed to reset overload: {str(e)}'
            self.get_logger().error(response.message)

        return response

    def load_board_calibration(self):
        """Use the finger angles stored on the OpenRB-150 if it stores any, else the parameters.

        Angles also set by the launch file are compared with the stored ones, so that a launch
        file that names another gripper's angles or port (a swap) is reported.
        """
        board_id = int(self.get_parameter('board_calibration_id').value)
        tolerance = float(self.get_parameter('calibration_tolerance_deg').value)
        given = {n: float(self.get_parameter(n).value) for n in ANGLE_NAMES}
        launched = given != DEFAULT_FINGER_ANGLES
        source = 'the launch parameters' if launched else 'the default parameters'
        try:
            stored = read_calibration(Ax12.portHandler, Ax12.packetHandler, board_id)
        except BoardCalibrationError as e:
            self.get_logger().error(f'Calibration table at ID {board_id} not read ({e}); '
                                    f'finger angles from {source}')
            return
        if stored is None:
            self.get_logger().info(f'No calibration stored on the board at ID {board_id}; '
                                   f'finger angles from {source}')
            return
        ids = (self.gripper.Finger1.id, self.gripper.Finger2.id)
        if tuple(stored.finger_ids) != ids:
            self.get_logger().warning(
                f'The board stores finger IDs {stored.finger_ids}, the node uses {ids}')
        if launched:
            differences = angle_differences(stored.angles, given, tolerance)
            if differences:
                exchanged = (' The launch parameters give each finger the angles stored for the other.'
                             if fingers_exchanged(stored.angles, given, tolerance) else '')
                self.get_logger().error(
                    f"Finger angles of the launch parameters and of the board (label '{stored.label}') "
                    f'differ by more than {tolerance} deg: '
                    + '; '.join(f'{n} {b:.2f} on the board, {p:.2f} in the parameters'
                                for n, (b, p) in differences.items())
                    + f'.{exchanged} The node uses the angles of the board. A launch file that names '
                    "another gripper's port or angles gives this error.")
            else:
                self.get_logger().info(
                    f'Finger angles of the launch parameters agree with the board within {tolerance} deg')
        for name in ANGLE_NAMES:
            setattr(self.gripper, name[0].upper() + name[1:], stored.angles[name])
        self.set_parameters([Parameter(name, value=float(stored.angles[name]))
                             for name in ANGLE_NAMES])
        self.get_logger().info(f"Finger angles from the board, label '{stored.label}': "
                               + ', '.join(f'{n}={stored.angles[n]:.2f}' for n in ANGLE_NAMES))

    async def deligrasp_execute_callback(self, goal_handle):
        """Action callback for DeliGrasp execution"""
        self.get_logger().info('Executing DeliGrasp...')

        params = goal_handle.request.params
        feedback_msg = DeliGrasp.Feedback()

        try:
            # Phase 1: Approach - move to goal aperture
            feedback_msg.phase = 'approach'
            feedback_msg.current_aperture = params.goal_aperture
            feedback_msg.current_force = 0.0
            goal_handle.publish_feedback(feedback_msg)

            self.gripper.set_goal_aperture(
                params.goal_aperture,
                finger='both',
                record_load=False,
            )

            # Phase 2: Initial close with force control
            feedback_msg.phase = 'initial_close'
            goal_handle.publish_feedback(feedback_msg)

            # Use existing DeliGrasp implementation if available
            if hasattr(self.gripper, 'deligrasp'):
                final_aperture_mm, final_force_n, _, grasp_log = self.gripper.deligrasp(
                    x=params.goal_aperture,
                    fc=params.initial_force,
                    dx=params.additional_closure,
                    df=params.additional_force,
                    complete=params.complete_grasp
                )
                force_log = [float(entry.get('contact_force', 0.0)) for entry in grasp_log]
            else:
                # Simple fallback: just close with torque limit
                self.get_logger().warning('DeliGrasp not available, using simple close')
                self.gripper.set_force(params.initial_force, finger='both')
                self.gripper.close_gripper()
                final_aperture_mm = self.gripper.get_aperture()
                final_force_n = params.initial_force
                force_log = []

            # Return result
            result_msg = DeliGrasp.Result()
            result_msg.success = True
            result_msg.message = 'DeliGrasp completed successfully'
            result_msg.final_aperture = final_aperture_mm
            result_msg.final_force = float(final_force_n)
            result_msg.force_log = force_log

            goal_handle.succeed()
            return result_msg

        except Exception as e:
            self.get_logger().error(f'DeliGrasp failed: {e}')
            result_msg = DeliGrasp.Result()
            result_msg.success = False
            result_msg.message = f'DeliGrasp failed: {str(e)}'
            goal_handle.abort()
            return result_msg

    def destroy_node(self):
        """Clean shutdown"""
        self.get_logger().info('Shutting down Gripper Node...')
        try:
            # Open gripper before shutdown for safety
            self.gripper.open_gripper()
        except:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GripperNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
