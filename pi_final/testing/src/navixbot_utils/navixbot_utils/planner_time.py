#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient

class RVizPlannerTimer(Node):
    def __init__(self):
        super().__init__('rviz_planner_timer')
        
        # 1. Subscriber to RViz "Publish Point"
        self.subscription = self.create_subscription(
            PointStamped,
            '/clicked_point',
            self.listener_callback,
            10)
        
        # 2. Action Client for Nav2 Planner
        self._action_client = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        
        self.get_logger().info('Ready! Click "Publish Point" in RViz to measure latency.')

    def listener_callback(self, msg):
        # Record the exact time the message was received
        self.start_time = self.get_clock().now()
        
        self.get_logger().info(f'Point Received: x={msg.point.x:.2f}, y={msg.point.y:.2f}. Requesting Path...')
        
        # Send Goal to Nav2
        goal_msg = ComputePathToPose.Goal()
        goal_msg.goal.header.frame_id = 'map'
        goal_msg.goal.pose.position = msg.point
        goal_msg.goal.pose.orientation.w = 1.0  # Default orientation
        
        self._action_client.wait_for_server()
        self._action_client.send_goal_async(goal_msg).add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected by Nav2.')
            return
        goal_handle.get_result_async().add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        # Calculate final latency
        end_time = self.get_clock().now()
        duration = (end_time - self.start_time).nanoseconds / 1e6  # Convert to ms
        
        self.get_logger().info(f'>>> Planning Latency: {duration:.2f} ms\n')

def main():
    rclpy.init()
    node = RVizPlannerTimer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()

if __name__ == '__main__':
    main()