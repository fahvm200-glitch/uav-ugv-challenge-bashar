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

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    HistoryPolicy,
    ReliabilityPolicy,
    DurabilityPolicy,
)

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleLocalPosition,
)


class PX4OffboardTest(Node):
    """Test PX4 Offboard communication without arming the vehicle."""

    def __init__(self):
        super().__init__('px4_offboard_test')

        # QoS for messages sent TO PX4.
        # PX4 input topics use BEST_EFFORT and VOLATILE.
        px4_input_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        # QoS for messages received FROM PX4.
        px4_output_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Fixed position target, captured from the first valid measurement.
        self.hold_position = None

        # Time when the most recent valid position was received.
        self.last_position_time = None

        # Subscribe to PX4 local-position measurements.
        self.position_subscriber = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position',
            self.position_callback,
            px4_output_qos,
        )

        # Publish the Offboard heartbeat.
        self.offboard_publisher = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            px4_input_qos,
        )

        # Publish the position setpoint.
        self.setpoint_publisher = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            px4_input_qos,
        )

        # Execute the publishing callback every 0.1 seconds (10 Hz).
        self.timer = self.create_timer(0.1, self.timer_callback)

        self.get_logger().info(
            'PX4 communication test started. '
            'Arming and mode switching are disabled.'
        )

    def position_callback(self, msg):
        """Accept valid local-position measurements from PX4."""
        if not (msg.xy_valid and msg.z_valid):
            return

        position = (msg.x, msg.y, msg.z)

        if not all(math.isfinite(value) for value in position):
            return

        # Capture the initial position only once.
        if self.hold_position is None:
            self.hold_position = position

            self.get_logger().info(
                f'Initial hold position captured: '
                f'x={msg.x:.2f}, y={msg.y:.2f}, z={msg.z:.2f}'
            )

        self.last_position_time = time.monotonic()

    def timer_callback(self):
        """Publish the heartbeat and, when safe, the hold setpoint."""
        # PX4 Offboard heartbeat.
        heartbeat = OffboardControlMode()
        heartbeat.timestamp = self.get_clock().now().nanoseconds // 1000
        heartbeat.position = True

        self.offboard_publisher.publish(heartbeat)

        # Wait until a valid position has been received.
        if self.hold_position is None:
            self.get_logger().warning(
                'Waiting for a valid PX4 local-position measurement.',
                throttle_duration_sec=5.0,
            )
            return

        # Do not use a position measurement older than one second.
        position_age = time.monotonic() - self.last_position_time

        if position_age > 1.0:
            self.get_logger().warning(
                'PX4 position measurement is stale. '
                'Skipping the position setpoint.',
                throttle_duration_sec=2.0,
            )
            return

        x, y, z = self.hold_position

        setpoint = TrajectorySetpoint()
        setpoint.timestamp = self.get_clock().now().nanoseconds // 1000

        # Position is controlled in the PX4 NED coordinate frame.
        setpoint.position = [float(x), float(y), float(z)]

        # NaN means these quantities are not controlled.
        setpoint.velocity = [
            float('nan'),
            float('nan'),
            float('nan'),
        ]

        setpoint.acceleration = [
            float('nan'),
            float('nan'),
            float('nan'),
        ]

        setpoint.jerk = [
            float('nan'),
            float('nan'),
            float('nan'),
        ]

        setpoint.yaw = float('nan')
        setpoint.yawspeed = float('nan')

        self.setpoint_publisher.publish(setpoint)


def main(args=None):
    """Initialize and run the PX4 communication-test node."""
    rclpy.init(args=args)

    node = PX4OffboardTest()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
