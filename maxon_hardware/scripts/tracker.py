#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64


class XAxisDepthTracker(Node):
    """
    Simple proportional controller for x-axis based on depth camera seam/path error.

    Subscribes:
      - /x_axis_error : std_msgs/Float64   (error [m] or [pixels])

    Publishes:
      - /x_axis_controller/commands : std_msgs/Float64   (target position [m])
    """

    def __init__(self):
        super().__init__('x_axis_depth_tracker')

        # Parameters
        self.declare_parameter('kx', -1.0)        # gain (position [m] per error unit)
        self.declare_parameter('center_x', 0.0)   # x position when error == 0 (m)
        self.declare_parameter('x_min', -0.05)    # mechanical limit [m]
        self.declare_parameter('x_max',  0.05)    # mechanical limit [m]
        self.declare_parameter('command_rate', 20.0)  # Hz

        self.kx = self.get_parameter('kx').get_parameter_value().double_value
        self.center_x = self.get_parameter('center_x').get_parameter_value().double_value
        self.x_min = self.get_parameter('x_min').get_parameter_value().double_value
        self.x_max = self.get_parameter('x_max').get_parameter_value().double_value

        cmd_rate = self.get_parameter('command_rate').get_parameter_value().double_value
        self.dt = 1.0 / cmd_rate

        # Internal state
        self.last_error = 0.0
        self.last_cmd = self.center_x

        # Publisher to the forward_command_controller
        self.cmd_pub = self.create_publisher(Float64, '/x_axis_controller/commands', 10)

        # Subscriber from seam/path detection
        self.error_sub = self.create_subscription(
            Float64,
            '/x_axis_error',
            self.error_callback,
            10
        )

        # Timer to send commands periodically
        self.timer = self.create_timer(self.dt, self.timer_callback)

        self.get_logger().info('x_axis_depth_tracker node started.')

    def error_callback(self, msg: Float64):
        # Store the latest error (e.g., seam offset)
        self.last_error = msg.data

    def timer_callback(self):
        # Simple proportional control:
        # target_x = center_x + kx * error
        target_x = self.center_x + self.kx * self.last_error

        # Saturate to mechanical limits
        target_x = max(self.x_min, min(self.x_max, target_x))

        # Only publish if changed significantly (optional)
        if abs(target_x - self.last_cmd) > 1e-4:
            cmd_msg = Float64()
            cmd_msg.data = target_x
            self.cmd_pub.publish(cmd_msg)
            self.last_cmd = target_x


def main(args=None):
    rclpy.init(args=args)
    node = XAxisDepthTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
