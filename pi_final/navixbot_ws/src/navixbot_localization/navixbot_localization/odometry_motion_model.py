#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseArray, Pose
from tf_transformations import euler_from_quaternion, quaternion_from_euler
from math import sin, cos, atan2, sqrt, fabs, pi
import time
import random


def angle_diff(a, b):
    a = atan2(sin(a), cos(a))
    b = atan2(sin(b), cos(b))
    d1 = a - b
    d2 = 2 * pi - fabs(d1)
    if d1 > 0:
        d2 *= -1.0
    if fabs(d1) < fabs(d2):
        return d1
    else:
        return d2



class OdometryMotionModel(Node):
    def __init__(self):
        super().__init__("odometry_motion_model")

        #support variable to indicate the first odometry message
        self.is_first_odom = True
        #other support variables 
        self.last_odom_x = 0.0
        self.last_odom_y = 0.0
        self.last_odom_theta = 0.0


        #parameters to configure this node
        self.declare_parameter("alpha1", 0.1)
        self.declare_parameter("alpha2", 0.1)
        self.declare_parameter("alpha3", 0.1)
        self.declare_parameter("alpha4", 0.1)
        self.declare_parameter("nr_samples", 300)
        
        #fetch the runtime values of the parameters
        self.alpha1 = self.get_parameter("alpha1").get_parameter_value().double_value
        self.alpha2 = self.get_parameter("alpha2").get_parameter_value().double_value
        self.alpha3 = self.get_parameter("alpha3").get_parameter_value().double_value
        self.alpha4 = self.get_parameter("alpha4").get_parameter_value().double_value
        self.nr_samples = self.get_parameter("nr_samples").get_parameter_value().integer_value

        if self.nr_samples >=0:

            #create the instance of PoseArray()
            self.samples = PoseArray()
            self.samples.poses = [Pose() for _ in range (self.nr_samples)] #initialize to vector of empty poses
        else:
            self.get_logger().fatal("Invalid number of samples requested: %d", self.nr_samples)
            return


        #subscriber to the navixbot odometry
        self.odom_sub_ = self.create_subscription(Odometry, "navixbot_controller/odom",  self.odomCallback, 10)
        #publisher to publish the PoseArray obtained after passing odometry through odometry motion model
        self.pose_array_pub_ = self.create_publisher(PoseArray, "odometry_motion_model/samples", 10)

    def odomCallback(self, odom):

        #store the orientation (quaternion)
        q = [odom.pose.pose.orientation.x, odom.pose.pose.orientation.y, odom.pose.pose.orientation.z,
             odom.pose.pose.orientation.w]
        
        #convert it to euler's angles
        roll, pitch, yaw = euler_from_quaternion(q)

        if self.is_first_odom:
            #update the support variables
            self.last_odom_x = odom.pose.pose.position.x
            self.last_odom_y = odom.pose.pose.position.y
            self.last_odom_theta = yaw

            self.samples.header.frame_id = odom.header.frame_id
            self.is_first_odom = False
            return

        #calculate the increments
        odom_x_increment = odom.pose.pose.position.x - self.last_odom_x
        odom_y_increment = odom.pose.pose.position.y - self.last_odom_y
        odom_theta_increment = angle_diff(yaw, self.last_odom_theta)


        #implementation of odometry motion model

        #calculating the elementary motions
        if sqrt(pow(odom_y_increment, 2) + pow(odom_x_increment, 2)) < 0.01:
            delta_rot1 = 0.0
        else:
            delta_rot1 = angle_diff(atan2(odom_y_increment, odom_x_increment), self.last_odom_theta)

        delta_transl = sqrt(pow(odom_y_increment, 2) + pow(odom_x_increment, 2))

        delta_rot2 = angle_diff(odom_theta_increment, delta_rot1)

        #calculate the variances
        rot1_variance = self.alpha1 * delta_rot1 * delta_rot1 + self.alpha2 * delta_transl * delta_transl
        transl_variance = self.alpha3 * delta_transl * delta_transl + self.alpha4 * (delta_rot1 + delta_rot2) * (delta_rot1 + delta_rot2)
        rot2_variance = self.alpha1 * delta_rot2 * delta_rot2 + self.alpha2 * delta_transl * delta_transl

        #reset the random number generator
        random.seed(int(time.time()))
        
        for sample in self.samples.poses:

            #random gaussian noises introduced to different particles
            rot1_noise = random.gauss(0.0, rot1_variance)
            transl_noise = random.gauss(0.0, transl_variance)
            rot2_noise = random.gauss(0.0, rot2_variance)

            #calculate the noise-free measurements

            delta_rot1_draw = angle_diff(delta_rot1, rot1_noise)
            delta_trans_draw = delta_transl - transl_noise
            delta_rot2_draw = angle_diff(delta_rot2, rot2_noise)

            sample_q = [sample.orientation.x, sample.orientation.y, sample.orientation.z, sample.orientation.w]
            sample_roll, sample_pitch, sample_yaw = euler_from_quaternion(sample_q)

            #update the positions and orientations using odometry motion model
            sample.position.x += delta_trans_draw * cos(sample_yaw + delta_rot1_draw)
            sample.position.y += delta_trans_draw * sin(sample_yaw + delta_rot1_draw)
            q = quaternion_from_euler(0.0, 0.0, sample_yaw + delta_rot1_draw + delta_rot2_draw)
            sample.orientation.x, sample.orientation.y, sample.orientation.z, sample.orientation.w = q


        #update the support variables
        self.last_odom_x = odom.pose.pose.position.x
        self.last_odom_y = odom.pose.pose.position.y
        self.last_odom_theta = yaw

        self.pose_array_pub_.publish(self.samples)
    

def main():
    rclpy.init()
    odometry_motion_model = OdometryMotionModel()
    rclpy.spin(odometry_motion_model)
    odometry_motion_model.destroy_node()
    rclpy.shutdown()

 

if __name__ == '__main__':
    main()
        
