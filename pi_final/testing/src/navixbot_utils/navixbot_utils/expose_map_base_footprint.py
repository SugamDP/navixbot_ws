#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import PoseStamped
import math

class PrecisionRecorder(Node):
    def __init__(self):
        super().__init__('precision_recorder_node')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # This creates the topic that rosbag will record
        self.publisher_ = self.create_publisher(PoseStamped, '/corrected_pose', 10)
        
        # 10Hz is standard for thesis-grade path analysis
        self.timer = self.create_timer(0.1, self.process_and_publish)
        self.get_logger().info("Precision Recorder Node Started. Topic: /corrected_pose")

    def process_and_publish(self):
        try:
            # Look up the FULL CHAIN (Map -> Base Footprint)
            now = rclpy.time.Time()
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', now)
            
            # 1. Create the PoseStamped message
            msg = PoseStamped()
            msg.header.stamp = t.header.stamp
            msg.header.frame_id = 'map'
            
            # 2. Assign High-Precision Position
            msg.pose.position.x = t.transform.translation.x
            msg.pose.position.y = t.transform.translation.y
            msg.pose.position.z = t.transform.translation.z
            
            # 3. Assign Orientation (Quaternion)
            msg.pose.orientation = t.transform.rotation
            
            # 4. Publish to the ROS2 Bus
            self.publisher_.publish(msg)
            
            # Optional: Keep a simple log so you know it's alive
            # We use .8f to match your thesis precision needs
            if self.get_clock().now().nanoseconds % 10**9 < 10**8: # Print once per second
                self.get_logger().info(f"Recording Pose -> X: {msg.pose.position.x:.8f}")

        except Exception as e:
            # Silently wait if TF isn't ready yet (common during startup)
            pass

def main():
    rclpy.init()
    node = PrecisionRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()