#include "navixbot_controller/simple_controller.hpp"

#include<Eigen/Geometry>
#include<tf2/LinearMath/Quaternion.h>
#include "geometry_msgs/msg/vector3.hpp"



using std::placeholders:: _1;

SimpleController::SimpleController(const std::string &name)
    : Node(name)
    , right_wheel_prev_pos_(0.0)
    , left_wheel_prev_pos_(0.0)
    , x_(0.0)
    , y_(0.0)
    , theta_(0.0)

{
    declare_parameter("wheel_radius", 0.033);
    declare_parameter("wheel_separation", 0.17);

    wheel_radius_ = get_parameter("wheel_radius").as_double();
    wheel_separation_ = get_parameter("wheel_separation").as_double();

    RCLCPP_INFO_STREAM(get_logger(), "Using wheel_radius "<< wheel_radius_);
    RCLCPP_INFO_STREAM(get_logger(), "Using wheel_separation "<< wheel_separation_);

    prev_time_ = get_clock()->now();


    wheel_cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/simple_velocity_controller/commands", 10);
    vel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>("/navixbot_controller/cmd_vel", 10, 
        std::bind(&SimpleController::velCallback, this, _1));
    
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>("/joint_states", 10, 
        std::bind(&SimpleController::jointCallback, this, _1));

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/navixbot_controller/odom", 10);//publisher to publish odometry message

    speed_conversion_ << wheel_radius_/2, wheel_radius_/2, wheel_radius_/wheel_separation_, -wheel_radius_/wheel_separation_;

    odom_msg_.header.frame_id = "odom";
    odom_msg_.child_frame_id = "base_footprint";
    //normalize the quaternion
    odom_msg_.pose.pose.orientation.x = 0.0;
    odom_msg_.pose.pose.orientation.y = 0.0;
    odom_msg_.pose.pose.orientation.z = 0.0;
    odom_msg_.pose.pose.orientation.w = 1.0;


    transform_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    


    //set the fields of transform_stamped_ 
    transform_stamped_.header.frame_id = "odom";
    transform_stamped_.child_frame_id = "base_footprint";



    RCLCPP_INFO_STREAM(get_logger(), "The conversion matrix is \n" << speed_conversion_);


}

void SimpleController::velCallback(const geometry_msgs::msg::TwistStamped &msg)
{
    Eigen::Vector2d robot_speed(msg.twist.linear.x, msg.twist.angular.z);

    Eigen::Vector2d wheel_speed = speed_conversion_.inverse() * robot_speed;

    std_msgs::msg::Float64MultiArray wheel_speed_msg;

    wheel_speed_msg.data.push_back(wheel_speed.coeff(1));
    wheel_speed_msg.data.push_back(wheel_speed.coeff(0));

    wheel_cmd_pub_ ->publish(wheel_speed_msg);

 
};

//callback for joint_sub_; calculate the wheel velocities and odom_pub; publish odometry data 
void SimpleController::jointCallback(const sensor_msgs::msg::JointState &state)
{
    double dp_left = state.position.at(0) - left_wheel_prev_pos_; //msg.position.at(1) gives position of left
    double dp_right = state.position.at(1) - right_wheel_prev_pos_;

    rclcpp::Time msg_time = state.header.stamp; //store the header.stamp on rclpcpp::Time object named msg_time
    rclcpp::Duration dt = msg_time - prev_time_;

    left_wheel_prev_pos_ = state.position.at(0);
    right_wheel_prev_pos_ = state.position.at(1);
    prev_time_ = msg_time;


    double fi_left = dp_left / dt.seconds();
    double fi_right = dp_right / dt.seconds();

    //kinematics portion
    double linear = (wheel_radius_ * fi_right + wheel_radius_ * fi_left) / 2;
    double angular = (wheel_radius_ * fi_right - wheel_radius_ * fi_left) / wheel_separation_;

    //odometry portion
    double d_s = (wheel_radius_ * dp_right + wheel_radius_ * dp_left) / 2;
    double d_theta = (wheel_radius_ * dp_right - wheel_radius_ * dp_left) / wheel_separation_;

    theta_ += d_theta;//overall orientation of the robot (along z)
    x_ += d_s * cos(theta_);
    y_ += d_s * sin(theta_);



    tf2::Quaternion q; //initialize a quaternion object
    q.setRPY(0, 0, theta_); //set the roll to 0, pitch to 0, yaw to theta_

    //set the fields in the message interface
    odom_msg_.pose.pose.orientation.x = q.x();
    odom_msg_.pose.pose.orientation.y = q.y();
    odom_msg_.pose.pose.orientation.z = q.z();
    odom_msg_.pose.pose.orientation.w = q.w();
    odom_msg_.header.stamp = get_clock()->now(); //set the current time stamp

    odom_msg_.pose.pose.position.x = x_;
    odom_msg_.pose.pose.position.y = y_;

    //error in ros2 jazzy
    //odom_msg_.twist.twist.linear = linear;
    //odom_msg_.twist.twist.angular = angular;



    geometry_msgs::msg::Vector3 linear_vec;
    linear_vec.x = linear; 
    linear_vec.y = 0.0;
    linear_vec.z = 0.0;

    geometry_msgs::msg::Vector3 angular_vec;
    angular_vec.x = 0.0;
    angular_vec.y = 0.0;
    angular_vec.z = angular; 

    odom_msg_.twist.twist.linear = linear_vec;
    odom_msg_.twist.twist.angular = angular_vec;
        

    // set the fields of transform_stamped_
    transform_stamped_.transform.translation.x = x_;
    transform_stamped_.transform.translation.y = y_;
    transform_stamped_.transform.rotation.x = q.x();
    transform_stamped_.transform.rotation.y = q.y();
    transform_stamped_.transform.rotation.z = q.z();
    transform_stamped_.transform.rotation.w = q.w();
    transform_stamped_.header.stamp = get_clock()->now();






    odom_pub_->publish(odom_msg_);//publish the message

    transform_broadcaster_->sendTransform(transform_stamped_);//send the transform (dynamic) between odom and base_footprint

    //RCLCPP_INFO_STREAM(get_logger(), "Linear: " << linear << " Angular: " <<angular);
    //RCLCPP_INFO_STREAM(get_logger(), "x: " << x_ << ", y: " << y_ << ", theta: " <<theta_);





}



int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SimpleController>("simple_controller");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}