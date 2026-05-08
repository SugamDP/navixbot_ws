#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped


class TrajectoryDrawer(Node):
    def __init__(self):
        super().__init__("trajectory_drawer")

        # Declare and get the odometry topic parameter
        self.declare_parameter("odom_topic", "navixbot_controller/odom")
        odom_topic = self.get_parameter("odom_topic").get_parameter_value().string_value

        # Subscriber to odometry
        self.odom_sub = self.create_subscription(
            Odometry,
            odom_topic,
            self.odometry_callback,
            10
        )

        # Publisher for trajectory path
        self.trajectory_pub = self.create_publisher(Path, "navixbot_controller/trajectory", 10)

        # Store trajectory poses
        self.trajectory = Path()

    def odometry_callback(self, msg: Odometry):
        # Update the header of the trajectory
        self.trajectory.header.frame_id = msg.header.frame_id
        self.trajectory.header.stamp = msg.header.stamp

        # Append current pose to the trajectory
        curr_pose = PoseStamped()
        curr_pose.header.frame_id = msg.header.frame_id
        curr_pose.header.stamp = msg.header.stamp
        curr_pose.pose = msg.pose.pose
        self.trajectory.poses.append(curr_pose)

        # Publish the trajectory
        self.trajectory_pub.publish(self.trajectory)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryDrawer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
