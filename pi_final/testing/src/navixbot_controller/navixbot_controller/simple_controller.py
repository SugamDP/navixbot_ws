#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import TwistStamped, TransformStamped
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import JointState
import numpy as np
from rclpy.time import Time #to convert to time object
from rclpy.constants import S_TO_NS # to convert ns to s
from nav_msgs.msg import Odometry; #interface to publish odometry message
import math
from tf_transformations import quaternion_from_euler
from tf2_ros import TransformBroadcaster #to broadcast the dynamic tf from odom to navixbot_footprint


class SimpleController(Node):
    def __init__(self):
        super().__init__("simple_controller")

        self.declare_parameter("wheel_radius", 0.033)
        self.declare_parameter("wheel_separation", 0.17)

        self.wheel_radius_ = self.get_parameter("wheel_radius").get_parameter_value().double_value
        self.wheel_separation_ = self.get_parameter("wheel_separation").get_parameter_value().double_value

        self.get_logger().info("Using wheel_radius %f" %self.wheel_radius_)
        self.get_logger().info("Using wheel_separation %f" %self.wheel_separation_)


        #support variables for kinematics (finding out the v and w)
        self.left_wheel_prev_pos_ = 0.0
        self.right_wheel_prev_pos_ = 0.0
        self.prev_time_ = self.get_clock().now()#initialize to the current moment of time while calling constructor

        #support variables for localization
        self.x_ = 0.0
        self.y_ = 0.0
        self.theta_ = 0.0



        #publisher for controller o/p
        self.wheel_cmd_pub_ = self.create_publisher(Float64MultiArray, "simple_velocity_controller/commands", 10)

        #subscriber to o/p of joy_teleop
        self.vel_sub_ = self.create_subscription(TwistStamped, "navixbot_controller/cmd_vel", self.velCallback, 10)

        #subscriber to joint_states, callback function determines the right and left wheel angualar velocities
        self.joint_sub_ = self.create_subscription(JointState, "joint_states", self.jointCallback, 10)

        #publisher to publish the calculated odometry data on the topic navixbot_controller/odom
        self.odom_pub_ = self.create_publisher(Odometry, "navixbot_controller/odom", 10)


        self.speed_conversion_ = np.array([[self.wheel_radius_/2, self.wheel_radius_/2], 
                                           [self.wheel_radius_/self.wheel_separation_, -self.wheel_radius_/self.wheel_separation_]])

        #initialization of odometry message for publisher
        self.odom_msg_ = Odometry()
        self.odom_msg_.header.frame_id = "odom"
        self.odom_msg_.child_frame_id = "base_footprint"
        self.odom_msg_.pose.pose.orientation.x = 0.0
        self.odom_msg_.pose.pose.orientation.y = 0.0
        self.odom_msg_.pose.pose.orientation.z = 0.0
        self.odom_msg_.pose.pose.orientation.w = 1.0



        #transform broadcaster instant (dynamic)
        self.br_ = TransformBroadcaster(self)
        self.transform_stamped_ = TransformStamped() #TransformStamped message
        self.transform_stamped_.header.frame_id = "odom" #the fixed odom frame
        self.transform_stamped_.child_frame_id = "base_footprint" #the moving frame i.e. base_footprint


        self.get_logger().info("The conversion matrix is %s" %self.speed_conversion_)


    def velCallback(self, msg):
        robot_speed = np.array([[msg.twist.linear.x], 
                                [msg.twist.angular.z]])
        
        wheel_speed = np.matmul(np.linalg.inv(self.speed_conversion_), robot_speed)
        wheel_speed_msg = Float64MultiArray()
        wheel_speed_msg.data = [wheel_speed[1, 0], wheel_speed[0, 0]]

        self.wheel_cmd_pub_.publish(wheel_speed_msg)
 
    def jointCallback(self, msg):

        # Print raw joint positions to check mapping
        # self.get_logger().info("Raw joint positions: Right: %.3f, Left: %.3f" % (msg.position[0], msg.position[1]))

        #from msg, position[1] corresponds to current pos of left wheel and position[0] corresponds to that of the right wheel
        dp_left = msg.position[0] - self.left_wheel_prev_pos_
        dp_right = msg.position[1] - self.right_wheel_prev_pos_
        dt = Time.from_msg(msg.header.stamp) - self.prev_time_ #Time.from_msg() converts into Time object

        #update the support variables
        self.left_wheel_prev_pos_ = msg.position[0]
        self.right_wheel_prev_pos_ = msg.position[1]
        self.prev_time_ = Time.from_msg(msg.header.stamp)

        fi_left = dp_left / (dt.nanoseconds / S_TO_NS)
        fi_right = dp_right / (dt.nanoseconds / S_TO_NS)

        #use kinematics equations to find out the v, w
        linear = (self.wheel_radius_ * fi_right + self.wheel_radius_ * fi_left) / 2
        angular = (self.wheel_radius_ * fi_right - self.wheel_radius_ * fi_left) / self.wheel_separation_

        #calculate delta displacement, delta angular displacement
        d_s = (self.wheel_radius_ * dp_right + self.wheel_radius_ * dp_left) / 2
        d_theta = (self.wheel_radius_ * dp_right - self.wheel_radius_ * dp_left) / self.wheel_separation_

        #add to the overall orientation of the robot
        self.theta_ += d_theta


        #resolve the components of d_s
        self.x_ += d_s * math.cos(self.theta_)
        self.y_ += d_s * math.sin(self.theta_)


        #setting the orientation in odom_msg_
        q = quaternion_from_euler(0, 0, self.theta_) #roll = 0, pitch = 0, yaw = self.theta_
        #assign to the odom_msg_
        self.odom_msg_.pose.pose.orientation.x = q[0]
        self.odom_msg_.pose.pose.orientation.y = q[1]
        self.odom_msg_.pose.pose.orientation.z = q[2]
        self.odom_msg_.pose.pose.orientation.w = q[3]
        self.odom_msg_.header.stamp = self.get_clock().now().to_msg() # assign the current time stamp

        self.odom_msg_.pose.pose.position.x = self.x_
        self.odom_msg_.pose.pose.position.y = self.y_

        #buggy
        #self.odom_msg_.twist.twist.linear = linear
        #self.odom_msg_.twist.twist.angular = angular

        self.odom_msg_.twist.twist.linear = Vector3(x=linear, y=0.0, z=0.0)
        self.odom_msg_.twist.twist.angular = Vector3(x=0.0, y=0.0, z=angular)

        #assign the fields of transform_stamped_ message      

        self.transform_stamped_.transform.translation.x = self.x_
        self.transform_stamped_.transform.translation.y = self.y_
        self.transform_stamped_.transform.rotation.x = q[0]
        self.transform_stamped_.transform.rotation.y = q[1]
        self.transform_stamped_.transform.rotation.z = q[2]
        self.transform_stamped_.transform.rotation.w = q[3]
        self.transform_stamped_.header.stamp = self.get_clock().now().to_msg()



        #publish the odom_msg_
        self.odom_pub_.publish(self.odom_msg_)

        #self.get_logger().info("linear: %f, angular: %f" % (linear, angular))
        #self.get_logger().info("x: %f, y: %f, theta: %f" %(self.x_, self.y_, self.theta_))


        self.br_.sendTransform(self.transform_stamped_)






def main():
     rclpy.init()
     simple_controller = SimpleController()
     rclpy.spin(simple_controller)
     simple_controller.destroy_node()
     rclpy.shutdown()


if __name__ == '__main__':
     main()
