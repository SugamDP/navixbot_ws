#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import smbus
import math

# MPU6050 Registers
PWR_MGMT_1     = 0x6B
SMPLRT_DIV     = 0x19
CONFIG         = 0x1A
GYRO_CONFIG    = 0x1B
INT_ENABLE     = 0x38
ACCEL_XOUT_H   = 0x3B
ACCEL_YOUT_H   = 0x3D
ACCEL_ZOUT_H   = 0x3F
GYRO_XOUT_H    = 0x43
GYRO_YOUT_H    = 0x45
GYRO_ZOUT_H    = 0x47

DEVICE_ADDRESS = 0x68

# Calibration offsets
ACCEL_OFFSET = [504.0, 65.0, 3113.0]
GYRO_OFFSET  = [-78.0, 141.0, -856.0]

# Scale factors
ACCEL_SCALE = 16384.0  # ±2g
GYRO_SCALE  = 131.0    # ±250°/s

class MPU6050Driver(Node):
    def __init__(self):
        super().__init__("mpu6050_driver")
        self.pub_ = self.create_publisher(Imu, "/imu/out", 10)

        self.timer_period = 0.01  # 100 Hz
        self.imu_msg_ = Imu()
        self.imu_msg_.header.frame_id = "base_footprint"

        self.is_connected_ = False
        self.init_i2c()
        self.timer_ = self.create_timer(self.timer_period, self.timer_callback)

    def timer_callback(self):
        try:
            if not self.is_connected_:
                self.init_i2c()

            acc_x = self.read_raw_data(ACCEL_XOUT_H) - ACCEL_OFFSET[0]
            acc_y = self.read_raw_data(ACCEL_YOUT_H) - ACCEL_OFFSET[1]
            acc_z = self.read_raw_data(ACCEL_ZOUT_H) - ACCEL_OFFSET[2]

            gyro_x = self.read_raw_data(GYRO_XOUT_H) - GYRO_OFFSET[0]
            gyro_y = self.read_raw_data(GYRO_YOUT_H) - GYRO_OFFSET[1]
            gyro_z = self.read_raw_data(GYRO_ZOUT_H) - GYRO_OFFSET[2]

            # Convert to m/s^2 and rad/s
            self.imu_msg_.linear_acceleration.x = (acc_x / ACCEL_SCALE) * 9.80665
            self.imu_msg_.linear_acceleration.y = (acc_y / ACCEL_SCALE) * 9.80665
            self.imu_msg_.linear_acceleration.z = (acc_z / ACCEL_SCALE) * 9.80665

            self.imu_msg_.angular_velocity.x = (gyro_x / GYRO_SCALE) * math.pi / 180
            self.imu_msg_.angular_velocity.y = (gyro_y / GYRO_SCALE) * math.pi / 180
            self.imu_msg_.angular_velocity.z = (gyro_z / GYRO_SCALE) * math.pi / 180

            self.imu_msg_.header.stamp = self.get_clock().now().to_msg()
            self.pub_.publish(self.imu_msg_)

        except OSError as e:
            self.get_logger().warn(f"MPU6050 read error: {e}")
            self.is_connected_ = False

    def init_i2c(self):
        try:
            self.bus_ = smbus.SMBus(1)
            self.bus_.write_byte_data(DEVICE_ADDRESS, SMPLRT_DIV, 7)
            self.bus_.write_byte_data(DEVICE_ADDRESS, PWR_MGMT_1, 1)
            self.bus_.write_byte_data(DEVICE_ADDRESS, CONFIG, 0)
            self.bus_.write_byte_data(DEVICE_ADDRESS, GYRO_CONFIG, 0)  # ±250°/s
            self.bus_.write_byte_data(DEVICE_ADDRESS, INT_ENABLE, 1)
            self.is_connected_ = True
            self.get_logger().info("MPU6050 initialized successfully")
        except OSError as e:
            self.is_connected_ = False
            self.get_logger().error(f"MPU6050 initialization failed: {e}")

    def read_raw_data(self, addr):
        high = self.bus_.read_byte_data(DEVICE_ADDRESS, addr)
        low = self.bus_.read_byte_data(DEVICE_ADDRESS, addr + 1)
        value = (high << 8) | low
        if value > 32767:
            value -= 65536
        return value


def main():
    rclpy.init()
    node = MPU6050Driver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()