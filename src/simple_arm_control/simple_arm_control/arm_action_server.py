#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from simple_arm_interfaces.action import MoveArm

class ArmActionServer(Node):
    def __init__(self):
        super().__init__('arm_action_server')
        
        self._action_server = ActionServer(
            self,
            MoveArm,
            'move_arm',
            self.execute_callback
        )
        self.get_logger().info('Arm Action Server Ready...')

    def execute_callback(self, goal_handle):
        self.get_logger().info('Executing goal...')
        
        # Get target from goal
        target = goal_handle.request.target_position
        feedback_msg = MoveArm.Feedback()
        
        # Simulate movement (loop 0 -> target)
        current_pos = 0.0
        step = 0.1
        
        while current_pos < target:
            # check if cancel requested (optional advanced step)
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info('Goal canceled')
                return MoveArm.Result(success=False, message="Canceled")

            # Update position
            current_pos += step
            feedback_msg.current_position = current_pos
            
            # Publish feedback
            self.get_logger().info(f'Feedback: {current_pos:.1f}')
            goal_handle.publish_feedback(feedback_msg)
            
            # Simulate hardware delay
            time.sleep(0.5)

        # Success!
        goal_handle.succeed()
        
        result = MoveArm.Result()
        result.success = True
        result.message = "Arm arrived at target!"
        return result

def main(args=None):
    rclpy.init(args=args)
    node = ArmActionServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()