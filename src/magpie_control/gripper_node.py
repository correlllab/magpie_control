"""
Gripper ROS2 Node - Wraps existing Gripper class for ROS control
"""

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.action import ActionServer
from std_srvs.srv import Trigger
from std_msgs.msg import Float64MultiArray, MultiArrayDimension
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
import numpy as np

# Import existing gripper class
from magpie_control.ax12 import Ax12
from magpie_control.board_calibration import (
    ANGLE_NAMES, BOARD_ID, BoardCalibrationError, read_calibration)
from magpie_control.gripper import Gripper


class GripperNode(Node):
    """ROS2 node wrapping Gripper class for control"""

    def __init__(self):
        super().__init__('gripper_node')

        # Declare parameters
        self.declare_parameter('auto_detect_port', True)
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('use_eflesh', False)
        self.declare_parameter('default_speed', 100)
        self.declare_parameter('default_torque', 200)

        # Per-gripper finger angle limits (degrees). Floats so per-gripper
        # calibration can use sub-degree precision. Defaults match the
        # historical hardcoded values in the Gripper class.
        self.declare_parameter('finger1theta_min', 85.0)
        self.declare_parameter('finger1theta_max', 176.0)
        self.declare_parameter('finger1theta_90', 150.0)
        self.declare_parameter('finger2theta_min', 218.0)
        self.declare_parameter('finger2theta_max', 304.0)
        self.declare_parameter('finger2theta_90', 245.0)
        # Take the six angles above from the calibration table on the gripper's OpenRB-150
        # (firmware/openrb_gripper_bridge) at ID board_calibration_id. Without a stored table,
        # as with the stock bridge firmware, the node keeps the parameters and logs a warning.
        self.declare_parameter('calibration_from_board', False)
        self.declare_parameter('board_calibration_id', BOARD_ID)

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

        # The six finger angles in use (degrees, in the order of ANGLE_NAMES), published once.
        # The publisher keeps the message (transient-local durability), so a subscriber that
        # requests this durability, or `ros2 topic echo`, receives it after a late start.
        self.pub_calibration = self.create_publisher(
            Float64MultiArray, 'gripper/calibration',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.publish_calibration()

        # Create publisher for gripper state
        self.pub_state = self.create_publisher(GripperState, 'gripper/state', 10)

        # Create timer for publishing state
        self.timer = self.create_timer(0.1, self.publish_state)  # 10 Hz

        self.get_logger().info('Gripper Node initialized')

    def publish_state(self):
        """Publish current gripper state"""
        try:
            msg = GripperState()
            msg.position = self.gripper.get_aperture()
            force = self.gripper.get_force(finger='both')
            msg.force = float(np.mean(force)) if isinstance(force, list) else float(force)
            temp = self.gripper.get_temp(finger='both')
            msg.temperature = float(np.mean(temp)) if isinstance(temp, list) else float(temp)
            msg.is_moving = False  # TODO: implement is_moving detection
            msg.contact_detected = False  # TODO: implement contact detection

            # Individual finger positions in millimeters.
            msg.finger_positions = [
                self.gripper.get_aperture(finger='right'),
                self.gripper.get_aperture(finger='left'),
            ]

            self.pub_state.publish(msg)
        except Exception as e:
            self.get_logger().warning(f'Error publishing gripper state: {e}')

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
            # Map force in Newtons to torque (simplified mapping)
            # TODO: Use proper force-to-torque conversion based on gripper geometry
            torque = int(min(max(request.max_force * 10, 0), 1023))

            self.get_logger().info(f'Setting gripper force limit to {request.max_force:.2f} N (torque={torque})')
            self.gripper.set_torque(torque)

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
        """Replace the six finger angles by those stored on the OpenRB-150, if it stores any."""
        board_id = int(self.get_parameter('board_calibration_id').value)
        try:
            stored = read_calibration(Ax12.portHandler, Ax12.packetHandler, board_id)
        except BoardCalibrationError as e:
            self.get_logger().error(f'Calibration table at ID {board_id} not read ({e}); '
                                    'finger angles from the parameters')
            return
        if stored is None:
            self.get_logger().warning(f'No calibration stored at ID {board_id}; '
                                      'finger angles from the parameters')
            return
        ids = (self.gripper.Finger1.id, self.gripper.Finger2.id)
        if tuple(stored.finger_ids) != ids:
            self.get_logger().warning(
                f'The board stores finger IDs {stored.finger_ids}, the node uses {ids}')
        for name in ANGLE_NAMES:
            setattr(self.gripper, name[0].upper() + name[1:], stored.angles[name])
        self.set_parameters([Parameter(name, value=float(stored.angles[name]))
                             for name in ANGLE_NAMES])
        self.get_logger().info(f"Finger angles from the board, label '{stored.label}': "
                               + ', '.join(f'{n}={stored.angles[n]:.2f}' for n in ANGLE_NAMES))

    def publish_calibration(self):
        """Publish the six finger angles the gripper uses."""
        msg = Float64MultiArray()
        msg.layout.dim = [MultiArrayDimension(label=','.join(ANGLE_NAMES), size=len(ANGLE_NAMES),
                                              stride=len(ANGLE_NAMES))]
        msg.data = [float(getattr(self.gripper, name[0].upper() + name[1:]))
                    for name in ANGLE_NAMES]
        self.pub_calibration.publish(msg)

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
