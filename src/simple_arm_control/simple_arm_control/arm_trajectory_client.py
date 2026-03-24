#!/usr/bin/env python3
"""
Arm Trajectory Client
Sends trajectories to the robot arm controller
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class ArmTrajectoryClient(Node):
    
    def __init__(self):
        super().__init__('arm_trajectory_client')
        
        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory'
        )
        
        self.get_logger().info('Waiting for action server...')
        self.action_client.wait_for_server()
        self.get_logger().info('Action server connected!')

    def send_trajectory(self, positions_list, times_list):
        """
        Send a trajectory to the arm.
        
        Args:
            positions_list: List of [shoulder, elbow, wrist] positions
            times_list: List of times (seconds) to reach each position
        """
        
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = [
            'shoulder_joint',
            'elbow_joint', 
            'wrist_joint'
        ]
        
        for positions, time_sec in zip(positions_list, times_list):
            point = JointTrajectoryPoint()
            point.positions = positions
            point.time_from_start = Duration(sec=int(time_sec))
            goal_msg.trajectory.points.append(point)
        
        self.get_logger().info('Sending trajectory...')
        future = self.action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)
        
        goal_handle = future.result()
        if goal_handle.accepted:
            self.get_logger().info('Goal accepted!')
            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, result_future)
            self.get_logger().info('Trajectory completed!')
        else:
            self.get_logger().error('Goal rejected!')


def main(args=None):
    rclpy.init(args=args)
    client = ArmTrajectoryClient()
    
    # Define a pick-and-place motion
    positions = [
        [0.0, 0.5, 0.0],     # Reach forward
        [0.0, 0.8, 0.0],     # Reach down
        [0.0, 0.8, 1.57],    # Rotate wrist
        [0.5, 0.3, 1.57],    # Move to side
        [0.0, 0.0, 0.0],     # Return home
    ]
    times = [2, 3, 4, 6, 8]
    
    client.send_trajectory(positions, times)
    
    client.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
