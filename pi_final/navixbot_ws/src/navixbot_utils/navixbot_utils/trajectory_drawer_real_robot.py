#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
import math


class TrajectoryDrawerReal(Node):
    def __init__(self):
        super().__init__("trajectory_drawer_real")

        # Parameters
        self.declare_parameter("odom_topic", "navixbot_controller/odom")
        self.declare_parameter("linear_threshold", 0.01)  # 1 cm
        self.declare_parameter("angular_threshold", 0.017)  # ~1 degree
        self.declare_parameter("publish_rate", 10.0)  # Hz

        odom_topic = self.get_parameter("odom_topic").get_parameter_value().string_value
        self.linear_thresh = self.get_parameter("linear_threshold").get_parameter_value().double_value
        self.angular_thresh = self.get_parameter("angular_threshold").get_parameter_value().double_value
        self.publish_rate = self.get_parameter("publish_rate").get_parameter_value().double_value

        # Subscribers and Publishers
        self.odom_sub = self.create_subscription(
            Odometry,
            odom_topic,
            self.odometry_callback,
            10
        )
        self.trajectory_pub = self.create_publisher(Path, "navixbot_controller/trajectory", 10)

        # Store trajectory and last appended pose
        self.trajectory = Path()
        self.last_pose = None

        # Timer for publishing
        self.create_timer(1.0 / self.publish_rate, self.publish_trajectory)

    def odometry_callback(self, msg: Odometry):
        curr_pose = msg.pose.pose

        if self.last_pose is None:
            # First point, always append
            self.append_pose(curr_pose, msg.header.frame_id)
            self.last_pose = curr_pose
            return

        # Compute linear distance
        dx = curr_pose.position.x - self.last_pose.position.x
        dy = curr_pose.position.y - self.last_pose.position.y
        linear_dist = math.hypot(dx, dy)

        # Compute angular distance (yaw only)
        yaw_last = self.quaternion_to_yaw(self.last_pose)
        yaw_curr = self.quaternion_to_yaw(curr_pose)
        angular_dist = abs(self.angle_diff(yaw_curr, yaw_last))

        # Append pose if moved enough
        if linear_dist >= self.linear_thresh or angular_dist >= self.angular_thresh:
            self.append_pose(curr_pose, msg.header.frame_id)
            self.last_pose = curr_pose

    def append_pose(self, pose, frame_id):
        now = self.get_clock().now().to_msg()
        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = frame_id
        pose_stamped.header.stamp = now
        pose_stamped.pose = pose
        self.trajectory.poses.append(pose_stamped)

    def publish_trajectory(self):
        if self.trajectory.poses:
            self.trajectory.header.stamp = self.get_clock().now().to_msg()
            if self.trajectory.poses:
                self.trajectory.header.frame_id = self.trajectory.poses[0].header.frame_id
            self.trajectory_pub.publish(self.trajectory)

    @staticmethod
    def quaternion_to_yaw(pose):
        # Extract yaw from quaternion
        x, y, z, w = pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def angle_diff(a, b):
        # Shortest angular difference
        diff = a - b
        while diff > math.pi:
            diff -= 2 * math.pi
        while diff < -math.pi:
            diff += 2 * math.pi
        return diff


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryDrawerReal()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

