#!/usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from simple_arm_interfaces.action import MoveArm

class ArmActionClient(Node):
    def __init__(self):
        super().__init__('arm_action_client')
        self._action_client = ActionClient(self, MoveArm, 'move_arm')

    def send_goal(self, target):
        goal_msg = MoveArm.Goal()
        goal_msg.target_position = float(target)

        self.get_logger().info('Waiting for server...')
        self._action_client.wait_for_server()

        self.get_logger().info(f'Sending goal: move to {target}...')
        
        # Send goal and register callback for response
        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, 
            feedback_callback=self.feedback_callback
        )
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            return

        self.get_logger().info('Goal accepted!')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f'Result: {result.message}')
        rclpy.shutdown()

    def feedback_callback(self, feedback_msg):
        pos = feedback_msg.feedback.current_position
        self.get_logger().info(f'>> Received Feedback: {pos:.1f}')

def main(args=None):
    rclpy.init(args=args)
    action_client = ArmActionClient()
    
    target = sys.argv[1] if len(sys.argv) > 1 else "1.0"
    action_client.send_goal(target)
    
    rclpy.spin(action_client)

if __name__ == '__main__':
    main()