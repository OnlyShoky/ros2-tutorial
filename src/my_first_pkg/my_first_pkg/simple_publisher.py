#!/usr/bin/env python3
"""
Simple Publisher Node for ROS2
Publishes messages at a configurable rate with a customizable prefix.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class SimplePublisher(Node):
    """A simple publisher node that uses launch parameters."""

    def __init__(self):
        # Initialize node
        super().__init__('simple_publisher')

        # -------------------------------
        # Declare parameters (with defaults)
        # -------------------------------
        self.declare_parameter('publish_rate', 1.0)           # Default: 1 Hz
        self.declare_parameter('message_prefix', 'Hello ROS2!')  # Default message prefix

        # -------------------------------
        # Retrieve parameter values
        # -------------------------------
        publish_rate = self.get_parameter('publish_rate').get_parameter_value().double_value
        message_prefix = self.get_parameter('message_prefix').get_parameter_value().string_value

        # -------------------------------
        # Debug logging
        # -------------------------------
        self.get_logger().info(f'Using publish_rate: {publish_rate} Hz')
        self.get_logger().info(f'Using message_prefix: "{message_prefix}"')

        # -------------------------------
        # Create publisher
        # -------------------------------
        self.publisher = self.create_publisher(String, '/my_topic', 10)

        # -------------------------------
        # Timer to publish messages at the specified rate
        # -------------------------------
        self.timer = self.create_timer(1.0 / publish_rate, self.timer_callback)

        # Counter for messages
        self.counter = 0
        self.message_prefix = message_prefix

        self.get_logger().info('Simple Publisher has started!')

    def timer_callback(self):
        """Publish message with counter and prefix."""
        msg = String()
        msg.data = f'{self.message_prefix} Count: {self.counter}'

        # Publish and log
        self.publisher.publish(msg)
        self.get_logger().info(f'Published: "{msg.data}"')

        self.counter += 1


def main(args=None):
    """Entry point for the ROS2 node."""
    rclpy.init(args=args)
    node = SimplePublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()