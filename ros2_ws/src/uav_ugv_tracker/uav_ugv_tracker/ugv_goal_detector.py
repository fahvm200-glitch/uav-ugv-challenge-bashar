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
# Licensed under the Apache License, Version 2.0

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool


class UGVGoalDetector(Node):
    """Publish a goal event when the UGV reaches its destination."""

    def __init__(self):
        super().__init__('ugv_goal_detector')

        self.declare_parameter('goal_x', 3.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('goal_tolerance', 0.30)

        self.goal_x = float(self.get_parameter('goal_x').value)
        self.goal_y = float(self.get_parameter('goal_y').value)
        self.tolerance = float(
            self.get_parameter('goal_tolerance').value
        )

        if (
            not math.isfinite(self.goal_x)
            or not math.isfinite(self.goal_y)
            or not math.isfinite(self.tolerance)
            or self.tolerance <= 0.0
        ):
            raise ValueError(
                'Goal coordinates and tolerance must be finite; '
                'tolerance must be positive.'
            )

        self.goal_published = False

        self.publisher = self.create_publisher(
            Bool, '/ugv/goal_reached', 10
        )

        self.subscription = self.create_subscription(
            PoseStamped,
            '/model/ugv/pose',
            self.pose_callback,
            10,
        )

        self.goal_timer = self.create_timer(
            0.5, self.publish_goal_event
        )

        self.get_logger().info(
            f'UGV goal detector active: '
            f'goal=({self.goal_x:.2f}, {self.goal_y:.2f}) m, '
            f'tolerance={self.tolerance:.2f} m'
        )

    def pose_callback(self, msg):
        """Check whether the UGV has entered the goal radius."""
        if self.goal_published:
            return

        x = msg.pose.position.x
        y = msg.pose.position.y

        if not math.isfinite(x) or not math.isfinite(y):
            return

        distance = math.hypot(
            x - self.goal_x,
            y - self.goal_y,
        )

        if distance <= self.tolerance:
            self.goal_published = True

            self.get_logger().info(
                f'UGV reached destination: distance={distance:.3f} m. '
                'UGV goal detected. Publishing goal event repeatedly.'
            )

    def publish_goal_event(self):
        """Keep publishing the reached state for connected subscribers."""
        if not self.goal_published:
            return

        event = Bool()
        event.data = True
        self.publisher.publish(event)


def main(args=None):
    rclpy.init(args=args)
    node = UGVGoalDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
