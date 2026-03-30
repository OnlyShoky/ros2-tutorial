#!/usr/bin/env python3
"""
Camera Image Subscriber
Receives and processes images from robot arm camera
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class CameraSubscriber(Node):
    
    def __init__(self):
        super().__init__('camera_subscriber')
        
        self.bridge = CvBridge()
        
        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )
        
        self.get_logger().info('Camera Subscriber started!')
        self.get_logger().info('Listening to /camera/image_raw')

    def image_callback(self, msg):
        """Process received camera image."""
        
        try:
            # Convert ROS Image to OpenCV format
            cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            
            # Get image dimensions
            height, width = cv_image.shape[:2]
            self.get_logger().info(f'Received image: {width}x{height}')
            
            # Optional: Display image (requires display)
            cv2.imshow('Robot Arm Camera', cv_image)
            cv2.waitKey(1)
            
        except Exception as e:
            self.get_logger().error(f'Error processing image: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = CameraSubscriber()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
