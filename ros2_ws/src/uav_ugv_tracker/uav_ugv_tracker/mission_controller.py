# Copyright 2026 Bashar Mustafa Ali Mohammed Ahmed
#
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

"""ROS 2 mission controller for the simulated UAV-UGV challenge."""

import csv
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    HistoryPolicy,
    ReliabilityPolicy,
    DurabilityPolicy,
)

from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)
from std_msgs.msg import Bool

from uav_ugv_tracker.coordinate_frames import (
    gazebo_enu_to_px4_ned_xy,
    horizontal_distance,
)
from uav_ugv_tracker.mission_logic import (
    MissionConfig,
    MissionState,
    MissionStateMachine,
    is_newer_timestamp,
)


class MissionController(Node):
    """Coordinate UGV tracking and PX4 position-setpoint publication."""

    def __init__(self):
        super().__init__('mission_controller')

        # Mission parameters.
        self.declare_parameter('hover_altitude', 5.0)
        self.declare_parameter('tracking_tolerance', 2.0)
        self.declare_parameter('pose_timeout', 1.0)
        self.declare_parameter('assist_altitude', 1.5)
        self.declare_parameter('search_radius', 2.0)
        self.declare_parameter('gazebo_origin_x', 0.0)
        self.declare_parameter('gazebo_origin_y', 0.0)
        self.declare_parameter(
            'csv_path',
            str(Path.home() / 'uav-ugv-challenge-bashar/results/mission_log_rerun.csv'),
        )

        self.hover_altitude = float(
            self.get_parameter('hover_altitude').value
        )
        self.tracking_tolerance = float(
            self.get_parameter('tracking_tolerance').value
        )
        self.pose_timeout = float(
            self.get_parameter('pose_timeout').value
        )
        self.assist_altitude = float(
            self.get_parameter('assist_altitude').value
        )
        self.search_radius = float(
            self.get_parameter('search_radius').value
        )
        self.gazebo_origin_x = float(
            self.get_parameter('gazebo_origin_x').value
        )
        self.gazebo_origin_y = float(
            self.get_parameter('gazebo_origin_y').value
        )

        if (
            not math.isfinite(self.hover_altitude)
            or self.hover_altitude <= 0.0
            or not math.isfinite(self.tracking_tolerance)
            or self.tracking_tolerance <= 0.0
            or not math.isfinite(self.pose_timeout)
            or self.pose_timeout <= 0.0
            or not math.isfinite(self.assist_altitude)
            or self.assist_altitude <= 0.0
            or not math.isfinite(self.search_radius)
            or self.search_radius <= 0.0
        ):
            raise ValueError(
                'Mission distance and timeout parameters must be finite and positive.'
            )

        # Mission state machine.
        self.machine = MissionStateMachine(
            MissionConfig(
                pose_timeout_s=self.pose_timeout,
                hold_duration_s=1.0,
            )
        )

        # Latest measurements and their local receipt times.
        self.uav_position = None
        self.uav_origin = None
        self.last_uav_time = None

        self.ugv_position = None
        self.last_ugv_time = None
        self.last_ugv_stamp_ns = None
        self.goal_reached = False

        # PX4 landing and arming feedback.
        self.vehicle_landed = False
        self.last_vehicle_landed_time = None
        self.vehicle_arming_state = None
        self.vehicle_nav_state = None
        self.vehicle_preflight_checks_pass = None
        self.last_vehicle_status_time = None
        self.vehicle_system_id = None
        self.vehicle_component_id = None

        # Safe PX4 startup sequence; no command is sent during initialization.
        self.startup_phase = 'WAITING_FOR_ESTIMATOR'
        self.startup_hold_position = None
        self.startup_prestream_start_time = None
        self.startup_phase_start_time = None

        self.startup_mode_command_sent = False
        self.startup_mode_ack_timestamp_baseline = None
        self.startup_mode_ack_timestamp = None
        self.startup_mode_ack_result = None

        self.startup_arm_command_sent = False
        self.startup_arm_ack_timestamp_baseline = None
        self.startup_arm_ack_timestamp = None
        self.startup_arm_ack_result = None

        self.last_command_ack = None
        self.last_command_ack_timestamp = 0
        self.disarm_command_ack_timestamp_baseline = None
        self.disarm_command_ack_timestamp = None
        self.disarm_command_source_system = None
        self.disarm_command_source_component = None
        self.disarm_command_sent = False
        self.disarm_command_ack_result = None

        # Native PX4 AUTO.LAND handover state.
        self.land_mode_command_sent = False
        self.land_mode_ack_timestamp_baseline = None
        self.land_mode_ack_timestamp = None
        self.land_mode_ack_result = None
        self.land_mode_handover_confirmed = False

        # Search pattern: four waypoints around the initial UAV position.
        radius = self.search_radius
        self.search_waypoints = [
            (radius, 0.0),
            (radius, radius),
            (0.0, radius),
            (-radius, radius),
            (-radius, 0.0),
            (-radius, -radius),
            (0.0, -radius),
            (radius, -radius),
        ]
        self.search_index = 0

        self.hold_position = None
        self.hold_start_time = None
        self.previous_state = self.machine.state

        # PX4 input QoS: BEST_EFFORT and VOLATILE.
        self.px4_input_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        # PX4 output QoS: BEST_EFFORT and TRANSIENT_LOCAL.
        self.px4_output_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Receive UGV pose from Gazebo.
        self.ugv_subscriber = self.create_subscription(
            PoseStamped,
            '/model/ugv/pose',
            self.ugv_callback,
            10,
        )

        # Receive UAV local position from PX4.
        self.uav_subscriber = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position',
            self.uav_callback,
            self.px4_output_qos,
        )

        # Receive the UGV goal signal.
        self.goal_subscriber = self.create_subscription(
            Bool,
            '/ugv/goal_reached',
            self.goal_callback,
            10,
        )

        # Receive PX4 landing detection.
        self.land_detected_subscriber = self.create_subscription(
            VehicleLandDetected,
            '/fmu/out/vehicle_land_detected',
            self.land_detected_callback,
            self.px4_output_qos,
        )

        # Receive PX4 arming and vehicle status.
        self.vehicle_status_subscriber = self.create_subscription(
            VehicleStatus,
            '/fmu/out/vehicle_status_v1',
            self.vehicle_status_callback,
            self.px4_output_qos,
        )

        # Receive acknowledgements for PX4 vehicle commands.
        self.command_ack_subscriber = self.create_subscription(
            VehicleCommandAck,
            '/fmu/out/vehicle_command_ack',
            self.command_ack_callback,
            self.px4_output_qos,
        )

        # Publish Offboard heartbeat and position setpoints.
        self.offboard_publisher = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            self.px4_input_qos,
        )
        self.setpoint_publisher = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            self.px4_input_qos,
        )
        self.vehicle_command_publisher = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            self.px4_input_qos,
        )

        # Prepare the CSV evaluation log.
        csv_path = Path(self.get_parameter('csv_path').value).expanduser()
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        self.csv_file = csv_path.open('w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            'elapsed_time_s',
            'mission_state',
            'uav_north_m',
            'uav_east_m',
            'uav_down_m',
            'ugv_north_m',
            'ugv_east_m',
            'horizontal_distance_m',
            'ugv_pose_age_s',
            'goal_reached',
        ])
        self.csv_file.flush()
        self.start_time = time.monotonic()

        # Run the controller at 10 Hz.
        self.timer = self.create_timer(0.1, self.timer_callback)

        self.get_logger().info(
            'Mission controller started. Waiting for valid PX4 position '
            'and status before requesting Offboard mode and arming.'
        )
        self.get_logger().info(
            f'Hover altitude: {self.hover_altitude:.2f} m; '
            f'tracking tolerance: {self.tracking_tolerance:.2f} m; '
            f'UGV pose timeout: {self.pose_timeout:.2f} s.'
        )
        self.get_logger().warning(
            'Coordinate alignment assumes the PX4 local origin corresponds '
            'to the configured Gazebo origin. Verify before flight.'
        )

    def uav_callback(self, msg):
        """Store valid PX4 local-position measurements."""
        if not (msg.xy_valid and msg.z_valid):
            return

        position = (msg.x, msg.y, msg.z)

        if not all(math.isfinite(value) for value in position):
            return

        self.uav_position = position
        self.last_uav_time = time.monotonic()

        if self.uav_origin is None:
            self.uav_origin = (msg.x, msg.y)
            self.get_logger().info(
                f'PX4 local origin captured: '
                f'north={msg.x:.2f}, east={msg.y:.2f}.'
            )

    def ugv_callback(self, msg):
        """Store a finite UGV pose with a newer Gazebo source timestamp."""
        position = (
            msg.pose.position.x,
            msg.pose.position.y,
        )

        if not all(math.isfinite(value) for value in position):
            return

        stamp_ns = (
            msg.header.stamp.sec * 1_000_000_000
            + msg.header.stamp.nanosec
        )
        if not is_newer_timestamp(stamp_ns, self.last_ugv_stamp_ns):
            return

        self.ugv_position = position
        self.last_ugv_stamp_ns = stamp_ns
        self.last_ugv_time = time.monotonic()

    def goal_callback(self, msg):
        """Store the UGV goal signal."""
        self.goal_reached = msg.data

    def land_detected_callback(self, msg):
        """Store PX4's landing-detection status."""
        self.vehicle_landed = bool(msg.landed)
        self.last_vehicle_landed_time = time.monotonic()

    def vehicle_status_callback(self, msg):
        """Store PX4 navigation, arming, and vehicle status."""
        self.vehicle_arming_state = msg.arming_state
        self.vehicle_nav_state = msg.nav_state
        self.vehicle_preflight_checks_pass = bool(
            msg.pre_flight_checks_pass
        )
        self.last_vehicle_status_time = time.monotonic()
        self.vehicle_system_id = msg.system_id
        self.vehicle_component_id = msg.component_id

    def command_ack_callback(self, msg):
        """Track startup and disarm acknowledgements separately."""
        self.last_command_ack = (msg.command, msg.result)

        if msg.timestamp > self.last_command_ack_timestamp:
            self.last_command_ack_timestamp = msg.timestamp

        # Startup Offboard mode request: MAV_CMD_DO_SET_MODE (176).
        if (
            msg.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE
            and self.startup_mode_command_sent
            and self.startup_mode_ack_timestamp_baseline is not None
            and msg.target_system == 1
            and msg.target_component == 1
            and msg.timestamp > self.startup_mode_ack_timestamp_baseline
            and (
                self.startup_mode_ack_timestamp is None
                or msg.timestamp > self.startup_mode_ack_timestamp
            )
        ):
            self.startup_mode_ack_timestamp = msg.timestamp
            self.startup_mode_ack_result = msg.result

            if msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
                self.get_logger().info(
                    'PX4 acknowledged the startup Offboard mode request.'
                )
            elif (
                msg.result
                == VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS
            ):
                self.get_logger().info(
                    'PX4 reports the Offboard mode request is in progress.'
                )
            else:
                self.get_logger().error(
                    'PX4 did not accept the startup Offboard mode request. '
                    f'Acknowledgement result: {msg.result}'
                )

        # Startup arming request: command 400, param1=1.
        # Do not confuse it with the later disarm request, also command 400.
        if (
            msg.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
            and self.startup_arm_command_sent
            and not self.disarm_command_sent
            and self.startup_arm_ack_timestamp_baseline is not None
            and msg.target_system == 1
            and msg.target_component == 1
            and msg.timestamp > self.startup_arm_ack_timestamp_baseline
            and (
                self.startup_arm_ack_timestamp is None
                or msg.timestamp > self.startup_arm_ack_timestamp
            )
        ):
            self.startup_arm_ack_timestamp = msg.timestamp
            self.startup_arm_ack_result = msg.result

            if msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
                self.get_logger().info(
                    'PX4 acknowledged the startup arming request.'
                )
            elif (
                msg.result
                == VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS
            ):
                self.get_logger().info(
                    'PX4 reports the startup arming request is in progress.'
                )
            else:
                self.get_logger().error(
                    'PX4 did not accept the startup arming request. '
                    f'Acknowledgement result: {msg.result}'
                )

        # Native PX4 AUTO.LAND request: MAV_CMD_DO_SET_MODE (176).
        if (
            msg.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE
            and self.land_mode_command_sent
            and self.land_mode_ack_timestamp_baseline is not None
            and msg.target_system == 1
            and msg.target_component == 1
            and msg.timestamp > self.land_mode_ack_timestamp_baseline
            and (
                self.land_mode_ack_timestamp is None
                or msg.timestamp > self.land_mode_ack_timestamp
            )
        ):
            self.land_mode_ack_timestamp = msg.timestamp
            self.land_mode_ack_result = msg.result

            if msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
                self.get_logger().info(
                    'PX4 accepted the native AUTO.LAND mode request.'
                )
            elif (
                msg.result
                == VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS
            ):
                self.get_logger().info(
                    'PX4 reports the AUTO.LAND mode request is in progress.'
                )
            else:
                self.get_logger().error(
                    'PX4 rejected the AUTO.LAND mode request. '
                    f'Acknowledgement result: {msg.result}. '
                    'Offboard control remains active; landing handover '
                    'has not been confirmed.'
                )

        # Existing disarm acknowledgement handling.
        if msg.command != VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM:
            return

        if not self.disarm_command_sent:
            return

        if self.disarm_command_source_system is None:
            return

        if (
            msg.target_system != self.disarm_command_source_system
            or msg.target_component != self.disarm_command_source_component
        ):
            return

        if (
            self.disarm_command_ack_timestamp_baseline is None
            or msg.timestamp <= self.disarm_command_ack_timestamp_baseline
        ):
            return

        if (
            self.disarm_command_ack_timestamp is not None
            and msg.timestamp <= self.disarm_command_ack_timestamp
        ):
            return

        self.disarm_command_ack_timestamp = msg.timestamp
        self.disarm_command_ack_result = msg.result

        if msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
            self.get_logger().info(
                'PX4 acknowledged the disarm command as accepted.'
            )
        elif msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS:
            self.get_logger().info(
                'PX4 reports that the disarm command is still in progress.'
            )
        else:
            self.get_logger().error(
                f'PX4 did not accept the disarm command. '
                f'Acknowledgement result: {msg.result}'
            )

    def send_startup_offboard_command(self):
        """Request PX4 Offboard mode once after the pre-stream."""
        if self.startup_mode_command_sent:
            return

        if self.startup_phase != 'PRESTREAM':
            return

        if self.vehicle_system_id is None or self.vehicle_component_id is None:
            return

        command = VehicleCommand()
        command.timestamp = self.get_clock().now().nanoseconds // 1000
        command.param1 = 1.0
        command.param2 = 6.0
        command.param3 = 0.0
        command.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
        command.target_system = self.vehicle_system_id
        command.target_component = self.vehicle_component_id
        command.source_system = 1
        command.source_component = 1
        command.from_external = True

        self.startup_mode_ack_timestamp_baseline = (
            self.last_command_ack_timestamp
        )
        self.startup_mode_ack_timestamp = None
        self.startup_mode_ack_result = None

        # Set the flag and phase before publishing to handle fast ACKs safely.
        self.startup_mode_command_sent = True
        self.startup_phase = 'WAITING_FOR_OFFBOARD'
        self.startup_phase_start_time = time.monotonic()

        self.vehicle_command_publisher.publish(command)

        self.get_logger().info(
            'Startup: Offboard mode command published; '
            'waiting for PX4 confirmation.'
        )

    def send_startup_arm_command(self):
        """Request normal PX4 arming once Offboard mode is confirmed."""
        if self.startup_arm_command_sent:
            return

        if self.startup_phase != 'WAITING_FOR_OFFBOARD':
            return

        if (
            self.vehicle_nav_state
            != VehicleStatus.NAVIGATION_STATE_OFFBOARD
        ):
            return

        if self.vehicle_system_id is None or self.vehicle_component_id is None:
            return

        command = VehicleCommand()
        command.timestamp = self.get_clock().now().nanoseconds // 1000
        command.param1 = float(VehicleCommand.ARMING_ACTION_ARM)
        command.param2 = 0.0
        command.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        command.target_system = self.vehicle_system_id
        command.target_component = self.vehicle_component_id
        command.source_system = 1
        command.source_component = 1
        command.from_external = True

        self.startup_arm_ack_timestamp_baseline = (
            self.last_command_ack_timestamp
        )
        self.startup_arm_ack_timestamp = None
        self.startup_arm_ack_result = None

        # Set the flag and phase before publishing to handle fast ACKs safely.
        self.startup_arm_command_sent = True
        self.startup_phase = 'WAITING_FOR_ARM'
        self.startup_phase_start_time = time.monotonic()

        self.vehicle_command_publisher.publish(command)

        self.get_logger().info(
            'Startup: normal arming command published; '
            'waiting for PX4 confirmation.'
        )

    def send_native_land_mode_command(self):
        """Request PX4 AUTO.LAND once after reaching the landing approach point."""
        if self.land_mode_command_sent:
            return

        if self.vehicle_system_id is None or self.vehicle_component_id is None:
            self.get_logger().error(
                'Cannot request AUTO.LAND: PX4 vehicle IDs are unavailable.'
            )
            return

        command = VehicleCommand()
        command.timestamp = self.get_clock().now().nanoseconds // 1000

        # PX4 custom mode: main mode AUTO (4), submode LAND (6).
        command.param1 = 1.0
        command.param2 = 4.0
        command.param3 = 6.0

        command.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
        command.target_system = self.vehicle_system_id
        command.target_component = self.vehicle_component_id
        command.source_system = 1
        command.source_component = 1
        command.from_external = True

        self.land_mode_ack_timestamp_baseline = (
            self.last_command_ack_timestamp
        )
        self.land_mode_ack_timestamp = None
        self.land_mode_ack_result = None

        # Set before publishing so a fast ACK cannot arrive before the flag.
        self.land_mode_command_sent = True
        self.vehicle_command_publisher.publish(command)

        self.get_logger().info(
            'AUTO.LAND command published after reaching the landing '
            'approach point; waiting for PX4 navigation-state confirmation.'
        )

    def send_disarm_command(self):
        """Request disarming once, after PX4 confirms the vehicle has landed."""
        if self.disarm_command_sent:
            return

        if self.vehicle_system_id is None or self.vehicle_component_id is None:
            return

        command = VehicleCommand()
        command.timestamp = self.get_clock().now().nanoseconds // 1000
        command.param1 = float(VehicleCommand.ARMING_ACTION_DISARM)
        command.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        command.target_system = self.vehicle_system_id
        command.target_component = self.vehicle_component_id

        # This single-vehicle SITL controller uses system/component ID 1
        # as its command source.
        command.source_system = 1
        command.source_component = 1
        command.from_external = True

        # Remember the sender IDs and the latest ACK timestamp so that
        # unrelated or previously received acknowledgements are rejected.
        self.disarm_command_source_system = command.source_system
        self.disarm_command_source_component = command.source_component
        self.disarm_command_ack_timestamp_baseline = (
            self.last_command_ack_timestamp
        )
        self.disarm_command_ack_timestamp = None

        # Mark the request as sent before publishing so that a fast
        # acknowledgement cannot arrive before the flag is updated.
        self.disarm_command_sent = True
        self.vehicle_command_publisher.publish(command)

        self.get_logger().info(
            'Disarm command published after confirmed landing; '
            'waiting for PX4 acknowledgement and disarmed status.'
        )

    def get_ugv_ned_position(self):
        """Convert the UGV Gazebo ENU position into PX4 local NED XY."""
        if self.ugv_position is None or self.uav_origin is None:
            return None

        return gazebo_enu_to_px4_ned_xy(
            self.ugv_position[0],
            self.ugv_position[1],
            self.gazebo_origin_x,
            self.gazebo_origin_y,
            0.0,
            0.0,
        )

    def publish_heartbeat(self):
        """Maintain the PX4 Offboard heartbeat."""
        heartbeat = OffboardControlMode()
        heartbeat.timestamp = self.get_clock().now().nanoseconds // 1000
        heartbeat.position = True
        self.offboard_publisher.publish(heartbeat)

    def publish_position_setpoint(self, north, east, down):
        """Publish a position target in PX4 NED coordinates."""
        setpoint = TrajectorySetpoint()
        setpoint.timestamp = self.get_clock().now().nanoseconds // 1000
        setpoint.position = [
            float(north),
            float(east),
            float(down),
        ]
        setpoint.velocity = [float('nan')] * 3
        setpoint.acceleration = [float('nan')] * 3
        setpoint.jerk = [float('nan')] * 3
        setpoint.yaw = float('nan')
        setpoint.yawspeed = float('nan')

        self.setpoint_publisher.publish(setpoint)

    def write_csv_row(self, ugv_ned, distance, pose_age):
        """Record mission state and measured horizontal separation."""
        uav = self.uav_position
        ugv_north = ugv_ned[0] if ugv_ned is not None else ''
        ugv_east = ugv_ned[1] if ugv_ned is not None else ''

        self.csv_writer.writerow([
            f'{time.monotonic() - self.start_time:.2f}',
            self.machine.state.name,
            f'{uav[0]:.3f}',
            f'{uav[1]:.3f}',
            f'{uav[2]:.3f}',
            ugv_north,
            ugv_east,
            f'{distance:.3f}' if distance is not None else '',
            f'{pose_age:.3f}' if pose_age is not None else '',
            self.goal_reached,
        ])
        self.csv_file.flush()

    def publish_startup_fallback_hold(self):
        """Republish the saved hold target while PX4 is in Offboard mode."""
        if self.startup_hold_position is None:
            return

        if (
            self.vehicle_nav_state
            != VehicleStatus.NAVIGATION_STATE_OFFBOARD
        ):
            return

        self.publish_position_setpoint(
            self.startup_hold_position[0],
            self.startup_hold_position[1],
            self.startup_hold_position[2],
        )

    def handle_startup_position_unavailable(self):
        """Reset pre-stream or fail safely if startup position is lost."""
        if self.startup_phase in (
            'WAITING_FOR_ESTIMATOR',
            'PRESTREAM',
        ):
            if self.startup_phase == 'PRESTREAM':
                self.get_logger().warning(
                    'Startup pre-stream reset: UAV position is unavailable.',
                    throttle_duration_sec=2.0,
                )

            self.startup_phase = 'WAITING_FOR_ESTIMATOR'
            self.startup_prestream_start_time = None
            self.startup_phase_start_time = None

        elif self.startup_phase in (
            'WAITING_FOR_OFFBOARD',
            'WAITING_FOR_ARM',
        ):
            self.startup_phase = 'FAILED'
            self.get_logger().error(
                'Startup failed: UAV position became unavailable '
                'after a startup command was sent.'
            )

        if self.startup_phase == 'FAILED':
            self.publish_startup_fallback_hold()

    def update_startup_sequence(self, now):
        """Advance safe PX4 startup; return True only when ready."""
        if self.startup_phase == 'READY':
            return True

        if self.startup_phase == 'FAILED':
            self.publish_startup_fallback_hold()
            return False

        status_age = (
            now - self.last_vehicle_status_time
            if self.last_vehicle_status_time is not None
            else None
        )
        status_is_fresh = (
            status_age is not None and status_age <= self.pose_timeout
        )

        if not status_is_fresh:
            if self.startup_phase in (
                'WAITING_FOR_ESTIMATOR',
                'PRESTREAM',
            ):
                self.startup_phase = 'WAITING_FOR_ESTIMATOR'
                self.startup_prestream_start_time = None
                self.startup_phase_start_time = None
            else:
                self.startup_phase = 'FAILED'
                self.get_logger().error(
                    'Startup failed: PX4 vehicle status became stale '
                    'after a startup command was sent.'
                )
                self.publish_startup_fallback_hold()
            return False

        if self.startup_phase == 'WAITING_FOR_ESTIMATOR':
            if (
                self.vehicle_arming_state
                != VehicleStatus.ARMING_STATE_DISARMED
            ):
                self.startup_phase = 'FAILED'
                self.get_logger().error(
                    'Startup blocked: PX4 is not confirmed disarmed.'
                )
                return False

            if self.vehicle_preflight_checks_pass is not True:
                self.get_logger().warning(
                    'Waiting for PX4 pre-flight checks to pass.',
                    throttle_duration_sec=5.0,
                )
                return False

            landing_is_fresh = (
                self.last_vehicle_landed_time is not None
                and now - self.last_vehicle_landed_time
                <= self.pose_timeout
            )

            if not landing_is_fresh or not self.vehicle_landed:
                self.get_logger().warning(
                    'Waiting for fresh PX4 confirmation that '
                    'the vehicle is landed.',
                    throttle_duration_sec=5.0,
                )
                return False

            self.startup_phase = 'PRESTREAM'
            self.startup_prestream_start_time = now
            self.startup_phase_start_time = now
            self.startup_hold_position = (
                self.uav_position[0],
                self.uav_position[1],
                self.uav_position[2],
            )

            self.get_logger().info(
                'Startup: valid PX4 position and status received; '
                'beginning Offboard pre-stream.'
            )

        if self.startup_phase in (
            'PRESTREAM',
            'WAITING_FOR_OFFBOARD',
            'WAITING_FOR_ARM',
        ):
            # Stream the saved position continuously during startup.
            if self.startup_hold_position is not None:
                self.publish_position_setpoint(
                    self.startup_hold_position[0],
                    self.startup_hold_position[1],
                    self.startup_hold_position[2],
                )

        if self.startup_phase == 'PRESTREAM':
            if (
                self.vehicle_arming_state
                != VehicleStatus.ARMING_STATE_DISARMED
            ):
                self.startup_phase = 'FAILED'
                self.get_logger().error(
                    'Startup failed: vehicle arming state changed '
                    'during the Offboard pre-stream.'
                )
                return False

            if self.vehicle_preflight_checks_pass is not True:
                self.get_logger().warning(
                    'Offboard request blocked: PX4 pre-flight '
                    'checks are not passing.',
                    throttle_duration_sec=5.0,
                )
                return False

            prestream_elapsed = (
                now - self.startup_prestream_start_time
            )

            if prestream_elapsed >= 1.2:
                if (
                    self.vehicle_system_id is None
                    or self.vehicle_component_id is None
                ):
                    self.startup_phase = 'FAILED'
                    self.get_logger().error(
                        'Startup failed: PX4 vehicle system or '
                        'component ID is unavailable.'
                    )
                    return False

                self.send_startup_offboard_command()

            return False

        if self.startup_phase == 'WAITING_FOR_OFFBOARD':
            if (
                self.startup_mode_ack_result is not None
                and self.startup_mode_ack_result not in (
                    VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED,
                    VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS,
                )
            ):
                self.startup_phase = 'FAILED'
                self.get_logger().error(
                    'Startup failed: PX4 rejected the Offboard request.'
                )
                return False

            if (
                self.vehicle_nav_state
                == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            ):
                if (
                    self.vehicle_system_id is None
                    or self.vehicle_component_id is None
                ):
                    self.startup_phase = 'FAILED'
                    self.get_logger().error(
                        'Startup failed: PX4 vehicle system or '
                        'component ID is unavailable; '
                        'cannot request arming.'
                    )
                    return False

                if self.vehicle_preflight_checks_pass is not True:
                    self.get_logger().warning(
                        'Arming request blocked: PX4 pre-flight '
                        'checks are not passing.',
                        throttle_duration_sec=5.0,
                    )
                    return False

                self.send_startup_arm_command()
                return False

            if (
                self.startup_phase_start_time is not None
                and now - self.startup_phase_start_time > 5.0
            ):
                self.startup_phase = 'FAILED'
                self.get_logger().error(
                    'Startup failed: PX4 did not enter Offboard mode '
                    'within 5 seconds.'
                )

            return False

        if self.startup_phase == 'WAITING_FOR_ARM':
            if (
                self.startup_arm_ack_result is not None
                and self.startup_arm_ack_result not in (
                    VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED,
                    VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS,
                )
            ):
                self.startup_phase = 'FAILED'
                self.get_logger().error(
                    'Startup failed: PX4 rejected the arming request.'
                )
                return False

            if (
                self.vehicle_nav_state
                != VehicleStatus.NAVIGATION_STATE_OFFBOARD
            ):
                self.startup_phase = 'FAILED'
                self.get_logger().error(
                    'Startup failed: PX4 left Offboard mode '
                    'while waiting for arming.'
                )
                return False

            if (
                self.vehicle_arming_state
                == VehicleStatus.ARMING_STATE_ARMED
            ):
                self.startup_phase = 'READY'
                self.startup_phase_start_time = now
                self.get_logger().info(
                    'Startup complete: PX4 is in Offboard mode '
                    'and armed. Mission may begin.'
                )
                return True

            if (
                self.startup_phase_start_time is not None
                and now - self.startup_phase_start_time > 5.0
            ):
                self.startup_phase = 'FAILED'
                self.get_logger().error(
                    'Startup failed: PX4 did not confirm arming '
                    'within 5 seconds.'
                )

            return False

        return False

    def timer_callback(self):
        """Update mission state and publish the corresponding setpoint."""
        if (
            self.vehicle_nav_state
            == VehicleStatus.NAVIGATION_STATE_AUTO_LAND
            and not self.land_mode_handover_confirmed
        ):
            self.land_mode_handover_confirmed = True
            self.get_logger().info(
                'PX4 confirmed AUTO.LAND. Offboard heartbeat and '
                'position-setpoint publishing are now stopped.'
            )

        if not self.land_mode_handover_confirmed:
            self.publish_heartbeat()

        now = time.monotonic()

        # PX4 position must be fresh before sending a position setpoint.
        if self.uav_position is None or self.last_uav_time is None:
            self.get_logger().warning(
                'Waiting for valid PX4 local position.',
                throttle_duration_sec=5.0,
            )
            self.handle_startup_position_unavailable()
            return

        uav_age = now - self.last_uav_time
        if uav_age > self.pose_timeout:
            self.get_logger().warning(
                'PX4 local position is stale; skipping position setpoint.',
                throttle_duration_sec=2.0,
            )
            self.handle_startup_position_unavailable()
            return

        # Complete safe PX4 startup before allowing mission transitions.
        if not self.update_startup_sequence(now):
            return

        # Calculate the age of the latest UGV pose using receipt time.
        ugv_age = (
            now - self.last_ugv_time
            if self.last_ugv_time is not None
            else None
        )
        ugv_is_fresh = (
            ugv_age is not None and ugv_age <= self.pose_timeout
        )

        pose_age = ugv_age if ugv_is_fresh else (
            ugv_age if ugv_age is not None else None
        )

        ugv_ned = self.get_ugv_ned_position() if ugv_is_fresh else None

        distance = None
        if ugv_ned is not None:
            distance = horizontal_distance(
                self.uav_position[0],
                self.uav_position[1],
                ugv_ned[0],
                ugv_ned[1],
            )

        # Determine whether takeoff to the commanded altitude is complete.
        takeoff_complete = (
            abs(self.uav_position[2] + self.hover_altitude) <= 0.25
        )

        # Determine whether the assistance descent has reached its target.
        assist_complete = (
            ugv_is_fresh
            and abs(self.uav_position[2] + self.assist_altitude) <= 0.25
        )

        old_state = self.machine.state
        hold_elapsed = (
            now - self.hold_start_time
            if self.hold_start_time is not None
            else 0.0
        )

        landed_and_disarmed = (
            self.vehicle_landed
            and self.vehicle_arming_state
            == VehicleStatus.ARMING_STATE_DISARMED
        )

        new_state = self.machine.update(
            takeoff_complete=takeoff_complete,
            pose_age_s=pose_age,
            goal_reached=self.goal_reached,
            assist_complete=assist_complete,
            landed_and_disarmed=landed_and_disarmed,
            hold_elapsed_s=hold_elapsed,
        )

        # Request disarming only after landing is confirmed by PX4.
        if (
            new_state == MissionState.LAND
            and self.vehicle_landed
            and self.vehicle_arming_state == VehicleStatus.ARMING_STATE_ARMED
        ):
            self.send_disarm_command()

        if old_state != new_state:
            self.get_logger().info(
                f'Mission transition: {old_state.name} -> {new_state.name}'
            )

        # Capture the current position when entering HOLD.
        if new_state == MissionState.HOLD and old_state != MissionState.HOLD:
            self.hold_position = (
                self.uav_position[0],
                self.uav_position[1],
            )
            self.hold_start_time = now
        elif new_state != MissionState.HOLD:
            self.hold_start_time = None
            self.hold_position = None

        self.previous_state = new_state

        # Default target altitude is 5 m above the local NED origin.
        target_down = -self.hover_altitude
        target_north = self.uav_position[0]
        target_east = self.uav_position[1]

        if new_state == MissionState.TAKEOFF:
            # Climb vertically above the initial UAV position.
            target_north, target_east = self.uav_origin

        elif new_state == MissionState.SEARCH:
            # Visit a bounded rectangular search pattern.
            offset_north, offset_east = self.search_waypoints[
                self.search_index
            ]
            target_north = self.uav_origin[0] + offset_north
            target_east = self.uav_origin[1] + offset_east

            waypoint_distance = horizontal_distance(
                self.uav_position[0],
                self.uav_position[1],
                target_north,
                target_east,
            )
            if waypoint_distance < 0.5:
                self.search_index = (
                    self.search_index + 1
                ) % len(self.search_waypoints)

        elif new_state == MissionState.TRACK:
            if ugv_ned is not None:
                target_north, target_east = ugv_ned

        elif new_state == MissionState.HOLD:
            # Hold the UAV's XY position while waiting for fresh UGV data.
            if self.hold_position is not None:
                target_north, target_east = self.hold_position

        elif new_state == MissionState.ASSIST:
            # Descend above the UGV only while its position is fresh.
            if ugv_ned is not None:
                target_north, target_east = ugv_ned
                target_down = -self.assist_altitude
            else:
                # Hold the complete current position if UGV data is stale.
                target_down = self.uav_position[2]

        elif new_state == MissionState.LAND:
            # First approach a point 1 m north of the UGV while
            # maintaining the assistance altitude.
            if ugv_ned is not None:
                target_north = ugv_ned[0] + 1.0
                target_east = ugv_ned[1]
                target_down = -self.assist_altitude

                approach_distance = horizontal_distance(
                    self.uav_position[0],
                    self.uav_position[1],
                    target_north,
                    target_east,
                )

                # Hand control to PX4 only after reaching the XY target.
                if (
                    approach_distance <= 0.25
                    and not self.land_mode_command_sent
                ):
                    self.send_native_land_mode_command()
            else:
                # Never approach or descend using an outdated UGV position.
                target_down = self.uav_position[2]

        elif new_state == MissionState.DONE:
            # Keep the measured position after landing and disarming.
            target_down = self.uav_position[2]

        if not self.land_mode_handover_confirmed:
            self.publish_position_setpoint(
                target_north,
                target_east,
                target_down,
            )

        self.write_csv_row(ugv_ned, distance, pose_age)

        if (
            new_state == MissionState.TRACK
            and distance is not None
            and distance > self.tracking_tolerance
        ):
            self.get_logger().warning(
                f'UAV-UGV separation is {distance:.2f} m; '
                f'target tolerance is {self.tracking_tolerance:.2f} m.',
                throttle_duration_sec=2.0,
            )

    def destroy_node(self):
        """Close the evaluation log before destroying the ROS node."""
        if hasattr(self, 'csv_file') and not self.csv_file.closed:
            self.csv_file.close()
        super().destroy_node()


def main(args=None):
    """Initialize and run the mission controller."""
    rclpy.init(args=args)
    node = MissionController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
