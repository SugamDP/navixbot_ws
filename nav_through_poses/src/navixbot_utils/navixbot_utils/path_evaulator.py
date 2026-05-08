#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
import math

class PathEvaluator(Node):
    """
    ROS2 Node to evaluate global planner path efficiency.

    Subscribes to the /plan topic (nav_msgs/Path) and computes:
    - Path length along the planner path
    - Euclidean distance between start and goal
    - Path Efficiency = Euclidean distance / Path length
    """

    def __init__(self):
        super().__init__('path_evaluator')

        # Subscribe to the global planner path
        self.subscription = self.create_subscription(
            Path,
            '/plan',  # Nav2 global planner topic
            self.path_callback,
            10)

        # Flag to process only the first path
        self.processed = False

    def path_callback(self, msg: Path):
        if self.processed:
            return  # Ignore further updates to avoid replanning noise

        if len(msg.poses) < 2:
            self.get_logger().warn("Received path with less than 2 poses. Skipping.")
            return

        # Extract start and goal coordinates
        start = msg.poses[0].pose.position
        goal = msg.poses[-1].pose.position

        x_start, y_start = start.x, start.y
        x_goal, y_goal = goal.x, goal.y

        # Compute Euclidean distance (straight-line)
        euclidean = math.sqrt((x_goal - x_start)**2 + (y_goal - y_start)**2)

        # Compute actual path length along the planner path
        path_length = 0.0
        for i in range(len(msg.poses) - 1):
            p1 = msg.poses[i].pose.position
            p2 = msg.poses[i + 1].pose.position
            path_length += math.sqrt((p2.x - p1.x)**2 + (p2.y - p1.y)**2)

        # Compute Path Efficiency (Euclidean / Path length)
        efficiency = euclidean / path_length if path_length > 0 else 0.0

        # Log results with 4 decimal digits
        self.get_logger().info(f"Start: ({x_start:.4f}, {y_start:.4f})")
        self.get_logger().info(f"Goal:  ({x_goal:.4f}, {y_goal:.4f})")
        self.get_logger().info(f"Path length: {path_length:.4f} m")
        self.get_logger().info(f"Euclidean distance: {euclidean:.4f} m")
        self.get_logger().info(f"Path Efficiency: {efficiency:.4f}")

        # Mark as processed to ignore further replans
        self.processed = True


def main(args=None):
    rclpy.init(args=args)
    node = PathEvaluator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()