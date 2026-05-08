#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
import math

class HighPrecisionNav(Node):
    def __init__(self):
        super().__init__('precision_tracker')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # Update at 2Hz
        self.timer = self.create_timer(0.5, self.get_precision_tf)

    def get_precision_tf(self):
        try:
            # Look up the FULL CHAIN (map -> odom -> base_footprint)
            now = rclpy.time.Time()
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', now)
            
            # Position Data
            px = t.transform.translation.x
            py = t.transform.translation.y
            
            # Raw Quaternion Orientation (xyzw)
            qx = t.transform.rotation.x
            qy = t.transform.rotation.y
            qz = t.transform.rotation.z
            qw = t.transform.rotation.w

            # Euler Conversion (Yaw)
            siny_cosp = 2 * (qw * qz + qx * qy)
            cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
            yaw_rad = math.atan2(siny_cosp, cosy_cosp)
            yaw_deg = math.degrees(yaw_rad)
            
            print(f"\n--- Timestamp: {t.header.stamp.sec}.{t.header.stamp.nanosec} ---")
            print(f"POSITION    | X: {px:.15f} | Y: {py:.15f}")
            print(f"QUATERNION  | x: {qx:.15f} | y: {qy:.15f} | z: {qz:.15f} | w: {qw:.15f}")
            print(f"HEADING     | Rad: {yaw_rad:.15f} | Deg: {yaw_deg:.15f}")
            
        except Exception as e:
            self.get_logger().info(f'Transform not ready: {e}')

def main():
    rclpy.init()
    node = HighPrecisionNav()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()

if __name__ == '__main__':
    main()