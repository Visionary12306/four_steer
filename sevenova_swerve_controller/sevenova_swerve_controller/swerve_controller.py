# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from typing import List
import math
import rclpy
from rclpy.clock import Clock, Time
from rclpy.duration import Duration as TimeDuration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from tf2_geometry_msgs import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import tf2_ros

from builtin_interfaces.msg import Duration as MsgDuration
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .control import BodyMotionCommand
from .drive_module import DriveModule
from .geometry import Point
from .profile import SingleVariableLinearProfile, SingleVariableSCurveProfile, TransientVariableProfile
from .safety import feedback_is_fresh, rate_limit_velocities, steering_is_aligned
from .states import DriveModuleMeasuredValues
from .steering_controller import DriveModuleDesiredValuesProfilePoint, ModuleFollowsBodySteeringController


def quaternion_from_euler(roll: float, pitch: float, yaw: float):
    half_roll = 0.5 * roll
    half_pitch = 0.5 * pitch
    half_yaw = 0.5 * yaw

    cr = math.cos(half_roll)
    sr = math.sin(half_roll)
    cp = math.cos(half_pitch)
    sp = math.sin(half_pitch)
    cy = math.cos(half_yaw)
    sy = math.sin(half_yaw)

    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class SwerveController(Node):
    def __init__(self):
        super().__init__("publisher_velocity_controller")
        # Declare all parameters
        self.declare_parameter("robot_base_frame", "base_footprint")
        self.declare_parameter("twist_topic", "cmd_vel")

        self.declare_parameter("position_controller_name", "position_controller")
        self.declare_parameter("velocity_controller_name", "velocity_controller")
        self.declare_parameter("cycle_fequency", 50)
        self.declare_parameter("motion_transition_duration", 1.0)
        self.declare_parameter("stop_transition_duration", 0.10)
        self.declare_parameter("command_timeout", 0.50)
        self.declare_parameter("joint_state_timeout", 0.10)
        self.declare_parameter("steering_alignment_tolerance", math.radians(5.0))

        self.declare_parameter("steering_joints", ["joint1", "joint2"])
        self.declare_parameter("drive_joints", ["joint1", "joint2"])
        self.declare_parameter("wheel_radius", 0.04)
        self.declare_parameter("wheel_width", 0.05)
        self.declare_parameter("steering_motor_maximum_velocity", 10.0)
        self.declare_parameter("steering_motor_minimum_acceleration", 0.1)
        self.declare_parameter("steering_motor_maximum_acceleration", 1.0)
        self.declare_parameter("drive_motor_maximum_velocity", 10.0)
        self.declare_parameter("drive_motor_minimum_acceleration", 0.1)
        self.declare_parameter("drive_motor_maximum_acceleration", 1.0)
        for module_name, default_x, default_y in [
            ("left_front", 0.125, 0.150),
            ("left_rear", -0.125, 0.150),
            ("right_rear", -0.125, -0.150),
            ("right_front", 0.125, -0.150),
        ]:
            self.declare_parameter(f"modules.{module_name}.x", default_x)
            self.declare_parameter(f"modules.{module_name}.y", default_y)

        self.get_logger().info(f'Initializing swerve controller ...')

        self.last_velocity_command: Twist = None

        self.robot_base_link = self.get_parameter("robot_base_frame").value

        # publish the module steering angle
        position_controller_name = self.get_parameter("position_controller_name").value
        steering_angle_publish_topic = "/" + position_controller_name + "/" + "commands"
        self.drive_module_steering_angle_publisher = self.create_publisher(
            Float64MultiArray,
            steering_angle_publish_topic,
            QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                durability=DurabilityPolicy.VOLATILE,
                depth=10))

        self.get_logger().info(
            f'Publishing steering angle changes on topic "{steering_angle_publish_topic}"'
        )

        # publish the module drive velocity
        velocity_controller_name = self.get_parameter("velocity_controller_name").value
        velocity_publish_topic = "/" + velocity_controller_name + "/" + "commands"
        self.drive_module_velocity_publisher = self.create_publisher(
            Float64MultiArray,
            velocity_publish_topic,
            QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                durability=DurabilityPolicy.VOLATILE,
                depth=10))

        self.get_logger().info(
            f'Publishing drive velocity changes on topic "{velocity_publish_topic}"'
        )

        # publish odometry
        odom_topic = "/odom"
        self.odometry_publisher = self.create_publisher(
            Odometry,
            odom_topic,
            QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                durability=DurabilityPolicy.VOLATILE,
                depth=10))
        self.get_logger().info(
            f'Publishing odometry information on topic "{odom_topic}"'
        )

        # Define TF broadcaster 
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Initialize odom TF 
        zero_odometry = Odometry()
        zero_odometry.header.stamp = self.get_clock().now().to_msg()
        zero_odometry.header.frame_id = "odom"
        zero_odometry.child_frame_id = self.robot_base_link
        zero_odometry.pose.pose.position.x = 0.0
        zero_odometry.pose.pose.position.y = 0.0
        zero_odometry.pose.pose.position.z = 0.0
        quat = quaternion_from_euler(0.0, 0.0, 0.0)
        zero_odometry.pose.pose.orientation.x = quat[0]
        zero_odometry.pose.pose.orientation.y = quat[1]
        zero_odometry.pose.pose.orientation.z = quat[2]
        zero_odometry.pose.pose.orientation.w = quat[3]
        self.send_odom_transform(zero_odometry)

        # self.send_static_tf()

        # Create the controller that will determine the correct drive commands for the different drive modules
        # Create the controller before we subscribe to state changes so that the first change that comes in gets
        # registered
        self.get_logger().info(f'Storing drive module information...')
        self.drive_modules = self.get_drive_modules()
        self.controller = ModuleFollowsBodySteeringController(self.drive_modules, self.get_motion_profile, self.write_log)

        # initialize the time tracking variables after we get the controller up and running
        # so that we can initialize the controller at the same time.
        self.store_time_and_update_controller_time()
        self.last_control_update_send_at = self.last_recorded_time
        self.last_velocity_command_received_at = self.last_recorded_time
        self.last_cmd_vel_message_at = self.last_recorded_time

        module_count = len(self.drive_modules)
        self.desired_position_values = [0.0] * module_count
        self.desired_velocity_values = [0.0] * module_count
        self.last_published_velocity_values = [0.0] * module_count
        self.last_command_publish_at = self.last_recorded_time
        self.last_position_msg = Float64MultiArray()
        self.last_position_msg.data = list(self.desired_position_values)
        self.last_velocity_msg = Float64MultiArray()
        self.last_velocity_msg.data = list(self.desired_velocity_values)
        self.last_joint_state_at = None
        self.joint_feedback_valid = False
        self.feedback_fault_reported = False
        self.alignment_stop_reported = False

        # Create the timer that is used to ensure that we publish movement data regularly
        self.cycle_time_in_hertz = self.get_parameter("cycle_fequency").value
        self.get_logger().info(
            f'Publishing changes at fequency: "{self.cycle_time_in_hertz}" Hz'
        )

        self.timer = self.create_timer(
            1.0 / self.cycle_time_in_hertz,
            self.timer_callback,
            callback_group=None,
            clock=self.get_clock())
        self.i = 0

        # Listen for state changes in the drive modules
        joint_state_topic = "joint_states"
        self.state_change_subscription = self.create_subscription(
            JointState,
            joint_state_topic,
            self.joint_states_callback,
            QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                durability=DurabilityPolicy.VOLATILE,
                depth=10)
        )

        self.get_logger().info(
            f'Listening for drive module state changes on "{joint_state_topic}"'
        )

        # Initialize the drive modules
        self.last_drive_module_state = self.initialize_drive_module_states(self.drive_modules)

        # Finally listen to the cmd_vel topic for movement commands. We could have a message incoming
        # at any point after we register so we set this subscription up last.
        twist_topic = self.get_parameter("twist_topic").value
        self.cmd_vel_subscription = self.create_subscription(
            Twist,
            twist_topic,
            self.cmd_vel_callback,
            QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                durability=DurabilityPolicy.VOLATILE,
                depth=10))
        self.get_logger().info(
            f'Listening for movement commands on topic "{twist_topic}"'
        )

    def cmd_vel_callback(self, msg: Twist):
        if msg == None:
            return

        if not all(math.isfinite(value) for value in (
                msg.linear.x, msg.linear.y, msg.angular.z)):
            self.get_logger().error("Received non-finite cmd_vel; commanding stop")
            msg = Twist()

        self.last_cmd_vel_message_at = self.get_clock().now()

        # If this twist message is the same as last time, then we don't need to do anything
        if self.last_velocity_command is not None:
            if msg.linear.x == self.last_velocity_command.linear.x and \
                msg.linear.y == self.last_velocity_command.linear.y and \
                msg.angular.z == self.last_velocity_command.angular.z:

                # The last command was the same as the current command. So just ignore it and move on.
                self.get_logger().debug(
                    f'Received a Twist message that is the same as the last message. Taking no action. Message was: "{msg}"'
                )

                return

        self.get_logger().info(
            f'Received a Twist message that is different from the last command. Processing message: "{msg}"'
        )

        # When we get a stream of command it is possible that each command is slightly different (looking at you ROS2 nav)
        # This means we reset the starting time of the change profile each time, which starts the process all over
        # Because we don't take the current steering velocity / drive acceleration into account we assume that we
        # start from rest. That is wrong. We should be starting from a place where we have the current
        # steering velocity / drive acceleration.

        self.store_time_and_update_controller_time()
        is_stop_command = (
            abs(msg.linear.x) < 1e-9
            and abs(msg.linear.y) < 1e-9
            and abs(msg.angular.z) < 1e-9
        )
        duration_parameter = (
            "stop_transition_duration"
            if is_stop_command
            else "motion_transition_duration"
        )
        transition_duration = max(
            float(self.get_parameter(duration_parameter).value),
            1.0 / self.cycle_time_in_hertz,
        )
        self.controller.on_desired_state_update(
            BodyMotionCommand(
                transition_duration,
                msg.linear.x,
                msg.linear.y,
                msg.angular.z
            )
        )

        self.last_velocity_command = msg
        self.last_velocity_command_received_at = self.last_recorded_time

    def get_drive_modules(self) -> List[DriveModule]:
        # Get the drive module information from the URDF and turn it into a list of drive modules.
        wheel_radius = self.get_parameter("wheel_radius").value
        wheel_width = self.get_parameter("wheel_width").value
        steering_motor_maximum_velocity = self.get_parameter("steering_motor_maximum_velocity").value
        steering_motor_minimum_acceleration = self.get_parameter("steering_motor_minimum_acceleration").value
        steering_motor_maximum_acceleration = self.get_parameter("steering_motor_maximum_acceleration").value
        drive_motor_maximum_velocity = self.get_parameter("drive_motor_maximum_velocity").value
        drive_motor_minimum_acceleration = self.get_parameter("drive_motor_minimum_acceleration").value
        drive_motor_maximum_acceleration = self.get_parameter("drive_motor_maximum_acceleration").value

        # store the steering joints
        steering_joint_names = self.get_parameter("steering_joints").value
        steering_joints = []
        for name in steering_joint_names:
            steering_joints.append(name)
            self.get_logger().info(
                f'Discovered steering joint: "{name}"'
            )

        # store the drive joints
        drive_joint_names = self.get_parameter("drive_joints").value
        drive_joints = []
        for name in drive_joint_names:
            drive_joints.append(name)
            self.get_logger().info(
                f'Discovered drive joint: "{name}"'
            )

        drive_modules: List[DriveModule] = []
        for drive_module_name in ["left_front", "left_rear", "right_rear", "right_front"]:
            drive_module = DriveModule(
                name=drive_module_name,
                steering_link=next((x for x in steering_joints if drive_module_name in x), "joint_steering_{}".format(drive_module_name)),
                drive_link=next((x for x in drive_joints if drive_module_name in x), "joint_drive_{}".format(drive_module_name)),
                steering_axis_xy_position=Point(
                    self.get_parameter(f"modules.{drive_module_name}.x").value,
                    self.get_parameter(f"modules.{drive_module_name}.y").value,
                    0.0),
                wheel_radius=wheel_radius,
                wheel_width=wheel_width,
                steering_motor_maximum_velocity=steering_motor_maximum_velocity,
                steering_motor_minimum_acceleration=steering_motor_minimum_acceleration,
                steering_motor_maximum_acceleration=steering_motor_maximum_acceleration,
                drive_motor_maximum_velocity=drive_motor_maximum_velocity,
                drive_motor_minimum_acceleration=drive_motor_minimum_acceleration,
                drive_motor_maximum_acceleration=drive_motor_maximum_acceleration
            )
            drive_modules.append(drive_module)

            self.get_logger().info(
                f'Configured drive module: "{drive_module.name}" ' +
                f'with steering link: "{drive_module.steering_link_name}" ' +
                f'and drive link: "{drive_module.driving_link_name}" ' +
                f'and position: ["{drive_module.steering_axis_xy_position.x}", "{drive_module.steering_axis_xy_position.y}"]'
            )

        return drive_modules

    def get_motion_profile(self, start: float, end: float) -> TransientVariableProfile:
        # return SingleVariableSCurveProfile(start, end)

        return SingleVariableLinearProfile(start, end)

    def initialize_drive_module_states(self, drive_modules: List[DriveModule]) -> List[DriveModuleMeasuredValues]:
        measured_drive_states: List[DriveModuleMeasuredValues] = []
        for drive_module in self.drive_modules:

            value = DriveModuleMeasuredValues(
                drive_module.name,
                drive_module.steering_axis_xy_position.x,
                drive_module.steering_axis_xy_position.y,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0
            )
            measured_drive_states.append(value)

            self.get_logger().info(
                f'Initializing drive module state for module: "{drive_module.name}"'
            )

        self.store_time_and_update_controller_time()
        self.controller.on_state_update(measured_drive_states)

        return measured_drive_states

    def joint_states_callback(self, msg: JointState):
        if msg == None:
            return

        # self.get_logger().debug(
        #     f'Received a JointState message: "{msg}"'
        # )

        # It would be better if we stored this message and processed it during our own timer loop. That way
        # we wouldn't be blocking the callback.

        joint_names: List[str] = msg.name
        joint_positions: List[float] = [pos for pos in msg.position]
        joint_velocities: List[float] = [vel for vel in msg.velocity]

        measured_drive_states: List[DriveModuleMeasuredValues] = []
        for index, drive_module in enumerate(self.drive_modules):
            if (
                    drive_module.steering_link_name not in joint_names
                    or drive_module.driving_link_name not in joint_names):
                self.joint_feedback_valid = False
                return

            steering_values_index = joint_names.index(drive_module.steering_link_name)
            drive_values_index = joint_names.index(drive_module.driving_link_name)
            if (
                    steering_values_index >= len(joint_positions)
                    or steering_values_index >= len(joint_velocities)
                    or drive_values_index >= len(joint_velocities)):
                self.joint_feedback_valid = False
                return

            steering_position = joint_positions[steering_values_index]
            steering_velocity = joint_velocities[steering_values_index]
            drive_joint_velocity = joint_velocities[drive_values_index]
            if not all(math.isfinite(value) for value in (
                    steering_position, steering_velocity, drive_joint_velocity)):
                self.joint_feedback_valid = False
                return

            measured_drive_states.append(DriveModuleMeasuredValues(
                drive_module.name,
                drive_module.steering_axis_xy_position.x,
                drive_module.steering_axis_xy_position.y,
                steering_position,
                steering_velocity,
                0.0,
                0.0,
                drive_joint_velocity * drive_module.wheel_radius,
                0.0,
                0.0
            ))

        # Ideally we would get the time from the message. And then check if we have gotten a more
        # recent message
        self.store_time_and_update_controller_time()
        self.controller.on_state_update(measured_drive_states)
        self.last_drive_module_state = measured_drive_states
        self.last_joint_state_at = self.last_recorded_time
        self.joint_feedback_valid = True

    def publish_odometry(self):
        body_state = self.controller.body_state_at_current_time()

        msg = Odometry()
        msg.header.stamp = self.last_recorded_time.to_msg()
        msg.header.frame_id = "odom"
        msg.child_frame_id = self.robot_base_link
        msg.pose.pose.position.x = body_state.position_in_world_coordinates.x
        msg.pose.pose.position.y = body_state.position_in_world_coordinates.y
        msg.pose.pose.position.z = body_state.position_in_world_coordinates.z

        quat = quaternion_from_euler(0.0, 0.0, body_state.orientation_in_world_coordinates.z)
        msg.pose.pose.orientation.x = quat[0]
        msg.pose.pose.orientation.y = quat[1]
        msg.pose.pose.orientation.z = quat[2]
        msg.pose.pose.orientation.w = quat[3]

        msg.twist.twist.linear.x = body_state.motion_in_body_coordinates.linear_velocity.x
        msg.twist.twist.linear.y = body_state.motion_in_body_coordinates.linear_velocity.y
        msg.twist.twist.linear.z = body_state.motion_in_body_coordinates.linear_velocity.z

        msg.twist.twist.angular.x = body_state.motion_in_body_coordinates.angular_velocity.x
        msg.twist.twist.angular.y = body_state.motion_in_body_coordinates.angular_velocity.y
        msg.twist.twist.angular.z = body_state.motion_in_body_coordinates.angular_velocity.z

        self.send_odom_transform(msg)

        # For now we ignore the covariances

        # self.get_logger().info(
        #     'Publishing odometry message {}'.format(msg)
        # )

        self.odometry_publisher.publish(msg)

    def send_odom_transform(self, odometry_msg: Odometry):
        transform = TransformStamped()
        transform.header.stamp = odometry_msg.header.stamp
        transform.header.frame_id = "odom"
        transform.child_frame_id = self.robot_base_link
        transform.transform.translation.x = odometry_msg.pose.pose.position.x
        transform.transform.translation.y = odometry_msg.pose.pose.position.y
        transform.transform.translation.z = odometry_msg.pose.pose.position.z
        transform.transform.rotation.x = odometry_msg.pose.pose.orientation.x
        transform.transform.rotation.y = odometry_msg.pose.pose.orientation.y
        transform.transform.rotation.z = odometry_msg.pose.pose.orientation.z
        transform.transform.rotation.w = odometry_msg.pose.pose.orientation.w
        self.tf_broadcaster.sendTransform(transform)

    def send_static_tf(self):
        tf_static_broadcaster = StaticTransformBroadcaster(self)
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "odom"
        transform.child_frame_id = self.robot_base_link
        transform.transform.translation.x = 0.0
        transform.transform.translation.y = 0.0
        transform.transform.translation.z = 0.0
        quat = quaternion_from_euler(0.0, 0.0, 0.0)
        transform.transform.rotation.x = quat[0]
        transform.transform.rotation.y = quat[1]
        transform.transform.rotation.z = quat[2]
        transform.transform.rotation.w = quat[3]
        tf_static_broadcaster.sendTransform(transform)

    def store_time_and_update_controller_time(self):
        time: Time = self.get_clock().now()
        seconds = time.nanoseconds * 1e-9
        self.controller.on_tick(seconds)
        self.last_recorded_time = time

    def timer_callback(self):
        self.store_time_and_update_controller_time()

        # always send out the odometry information
        self.publish_odometry()

        # Check if we actually have a movement profile to send
        current_time = self.get_clock().now()
        command_age = current_time - self.last_cmd_vel_message_at
        command_timeout = float(self.get_parameter("command_timeout").value)
        command_is_moving = (
            self.last_velocity_command is not None
            and (
                abs(self.last_velocity_command.linear.x) >= 1e-9
                or abs(self.last_velocity_command.linear.y) >= 1e-9
                or abs(self.last_velocity_command.angular.z) >= 1e-9
            )
        )
        if command_is_moving and command_age.nanoseconds * 1e-9 > command_timeout:
            self.get_logger().warning(
                f"No cmd_vel received for {command_timeout:.2f} s; commanding stop"
            )
            self.cmd_vel_callback(Twist())
            current_time = self.get_clock().now()

        trajectory_running_duration: TimeDuration = current_time - self.last_velocity_command_received_at
        # self.get_logger().debug(
        #     'Current trajectory duration {} s. Based on current time {} and sequence start time {}'.format(
        #         trajectory_running_duration,
        #         current_time,
        #         self.last_velocity_command_received_at
        #     )
        # )

        running_duration_as_float: float = trajectory_running_duration.nanoseconds * 1e-9
        # self.get_logger().debug(
        #     'Current trajectory duration {} s'.format(running_duration_as_float)
        # )

        if running_duration_as_float <= self.controller.min_time_for_profile:
            next_time_step = (
                current_time.nanoseconds * 1e-9 + 1.0 / self.cycle_time_in_hertz
            )
            drive_module_states = self.controller.drive_module_state_at_future_time(
                next_time_step
            )
            if len(drive_module_states) > 0:
                self._update_desired_module_commands(drive_module_states)

        self._publish_safe_module_commands(current_time)

    def _update_desired_module_commands(self, drive_module_states):
        steering_angle_values = []
        drive_velocity_values = []
        for index, module_state in enumerate(drive_module_states):
            steering_angle = module_state.steering_angle_in_radians
            if not math.isfinite(steering_angle):
                steering_angle = self.desired_position_values[index]
            steering_angle_values.append(steering_angle)

            linear_velocity = module_state.drive_velocity_in_meters_per_second
            wheel_radius = self.drive_modules[index].wheel_radius
            if (
                    not math.isfinite(linear_velocity)
                    or not math.isfinite(wheel_radius)
                    or math.isclose(wheel_radius, 0.0)):
                drive_velocity_values.append(0.0)
            else:
                drive_velocity_values.append(linear_velocity / wheel_radius)

        self.desired_position_values = steering_angle_values
        self.desired_velocity_values = drive_velocity_values

    def _publish_safe_module_commands(self, current_time: Time):
        feedback_age = float("inf")
        if self.last_joint_state_at is not None:
            feedback_age = (current_time - self.last_joint_state_at).nanoseconds * 1e-9
        feedback_fresh = feedback_is_fresh(
            self.joint_feedback_valid,
            feedback_age,
            float(self.get_parameter("joint_state_timeout").value),
        )

        if not feedback_fresh:
            safe_velocities = [0.0] * len(self.drive_modules)
            if not self.feedback_fault_reported:
                self.get_logger().error(
                    "Joint feedback is missing, invalid, or stale; inhibiting all drive wheels"
                )
                self.feedback_fault_reported = True
            if self.last_velocity_command is not None and any(
                    abs(value) > 1e-9 for value in self.desired_velocity_values):
                self.cmd_vel_callback(Twist())
                self.desired_velocity_values = [0.0] * len(self.drive_modules)
        else:
            self.feedback_fault_reported = False
            measured_angles = [
                state.orientation_in_body_coordinates.z
                for state in self.last_drive_module_state
            ]
            aligned = steering_is_aligned(
                self.desired_position_values,
                measured_angles,
                float(self.get_parameter("steering_alignment_tolerance").value),
            )
            if not aligned:
                safe_velocities = [0.0] * len(self.drive_modules)
                if not self.alignment_stop_reported:
                    self.get_logger().warning(
                        "Steering modules are not aligned; inhibiting all drive wheels"
                    )
                    self.alignment_stop_reported = True
            else:
                self.alignment_stop_reported = False
                period_seconds = max(
                    (current_time - self.last_command_publish_at).nanoseconds * 1e-9,
                    0.0,
                )
                maximum_accelerations = [
                    module.drive_motor_maximum_acceleration / module.wheel_radius
                    for module in self.drive_modules
                ]
                safe_velocities = rate_limit_velocities(
                    self.last_published_velocity_values,
                    self.desired_velocity_values,
                    maximum_accelerations,
                    period_seconds,
                )

        position_msg = Float64MultiArray()
        position_msg.data = list(self.desired_position_values)
        velocity_msg = Float64MultiArray()
        velocity_msg.data = list(safe_velocities)
        self.drive_module_steering_angle_publisher.publish(position_msg)
        self.drive_module_velocity_publisher.publish(velocity_msg)
        self.last_position_msg = position_msg
        self.last_velocity_msg = velocity_msg
        self.last_published_velocity_values = list(safe_velocities)
        self.last_command_publish_at = current_time
        self.last_control_update_send_at = self.last_recorded_time

    def write_log(self, text: str):
        self.get_logger().info(text)


def main(args=None):
    rclpy.init(args=args)
    node = SwerveController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
