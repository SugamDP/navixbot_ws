#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class KalmanFilter(Node):
    def __init__(self):
        super().__init__("kalman_filter")

        #subscriber to the noisy wheel odometry 
        self.odom_sub_ = self.create_subscription(Odometry, "navixbot_controller/odom_noisy",  self.odomCallback, 10)

        #subscriber to the imu data
        self.imu_sub_ = self.create_subscription(Imu, "imu/out", self.imuCallback, 10)

        #publisher to publish the odometry data after using kalman filter
        self.odom_pub_ = self.create_publisher(Odometry, "navixbot_controller/odom_kalman", 10)


        #initialize the parameters for gaussian distributionm (intial estimate)
        self.mean_ = 0.0
        self.variance_ = 1000.0

        #perform mono-dimensional kalman filter, so take angular velocity along z
        self.imu_angular_z_ = 0.0

        #is it the first odometry message???
        self.is_first_odom_ = True
        self.last_angular_z_ = 0.0 #support variable to store the last angular velocity along z


        self.motion_ = 0.0
        self.kalman_odom_ = Odometry() #store the filtered odometry message that is to be published 


        self.motion_variance_  = 4.0 #variance of motion

        self.measurement_variance_ = 0.5 #variance of IMU reading


    def measurementUpdate(self): #measurement update state
        self.mean_ = (self.measurement_variance_ * self.mean_ + self.variance_ * self.imu_angular_z_) / (self.variance_ + self.measurement_variance_)
        self.variance_ =  (self.variance_ * self.measurement_variance_) / (self.variance_ + self.measurement_variance_)




    def statePrediction(self):
        self.mean_ = self.mean_ + self.motion_
        self.variance_ = self.variance_ + self.motion_variance_




    def imuCallback(self, imu):
        self.imu_angular_z_ = imu.angular_velocity.z # store the angular velocity along z from the data
    
        
    def odomCallback(self, odom):
        self.kalman_odom_ = odom #initalize the filtered odometry message to the message received

        #if it is the first iteration, perform initial estimate -->find out prior belief
        if self.is_first_odom_:
            self.mean_ = odom.twist.twist.angular.z #set the mean to the received angular velocity along the z
            self.last_angular_z_ = odom.twist.twist.angular.z #update the support variable
            self.is_first_odom_ = False #set the is_first_odom_ to false and return 
            return
        
        self.motion_ = odom.twist.twist.angular.z - self.last_angular_z_ #difference of current and previous one
        
        self.statePrediction()

        self.measurementUpdate()


        #assign the best estimate after kalman filter
        self.kalman_odom_.twist.twist.angular.z = self.mean_
        self.odom_pub_.publish(self.kalman_odom_) #publish the odom message

        self.last_angular_z_ = odom.twist.twist.angular.z #update --> added self


        


def main():
    rclpy.init()
    kalman_filter = KalmanFilter()
    rclpy.spin(kalman_filter)
    kalman_filter.destroy_node()
    rclpy.shutdown()

 

if __name__ == '__main__':
    main()
        
