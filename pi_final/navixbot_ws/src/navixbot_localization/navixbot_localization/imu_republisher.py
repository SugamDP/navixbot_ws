#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import time
from sensor_msgs.msg import Imu

imu_pub = None #define the imu_pub as globally



def imuCallback(imu):
    #specify the usage of global imu_pub
    global imu_pub
    imu.header.frame_id = "base_footprint_ekf" #change the frame_id to base_footprint_ekf
    imu_pub.publish(imu)

def main():
    #specify the usage of global imu_pub
    global imu_pub
    rclpy.init()
    node = Node("imu_republisher_node")
    time.sleep(1) #make the node sleep for 1 second
    imu_pub = node.create_publisher(Imu, "imu_ekf", 10) #republish on the topic imu/ekf
    imu_sub = node.create_subscription(Imu, "imu/out", imuCallback, 10) #subscribe to the topic imu/out
    rclpy.spin(node)
    rclpy.shutdown()



if __name__ == '__main__':
    main()
