#include "navixbot_localization/odometry_motion_model.hpp"
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/utils.h>
#include <cmath>
#include <random>

using std::placeholders::_1;

double angle_diff(double a, double b)
{
    a = atan2(sin(a), cos(a));
    b = atan2(sin(b), cos(b));
    double d1 = a - b;
    double d2 = 2 * M_PI - fabs(d1);
    if (d1 > 0) {
        d2 *= -1.0;
    }
    if (fabs(d1) < fabs(d2)) {
        return d1;
    } else {
        return d2;  
    }
}

OdometryMotionModel::OdometryMotionModel(const std::string &name) 
    : Node(name),
    alpha1_(0.0),
    alpha2_(0.0),
    alpha3_(0.0),
    alpha4_(0.0),
    nr_samples_(300),
    last_odom_x_(0.0),
    last_odom_y_(0.0),
    last_odom_theta_(0.0),
    is_first_odom_(true)

{
    //define the alpha parameters for the odometry motion model
    declare_parameter("alpha1", 0.1);
    declare_parameter("alpha2", 0.1);
    declare_parameter("alpha3", 0.1);
    declare_parameter("alpha4", 0.1);
    declare_parameter("nr_samples", 300);

    //read the values of the parameters
    alpha1_ = get_parameter("alpha1").as_double();
    alpha2_ = get_parameter("alpha2").as_double();
    alpha3_ = get_parameter("alpha3").as_double();
    alpha4_ = get_parameter("alpha4").as_double();
    nr_samples_ = get_parameter("nr_samples").as_int();

    //check for valid no. of samples
    if(nr_samples_ > 0)
    {
        samples_.poses = std::vector<geometry_msgs::msg::Pose>(nr_samples_, geometry_msgs::msg::Pose());
    }
    else
    {
        RCLCPP_FATAL_STREAM(get_logger(), "Inavlid Number of Samples Requested: " << nr_samples_);
        return;
    }


    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("navixbot_controller/odom", 10, 
        std::bind(&OdometryMotionModel::odomCallback, this, _1));
    pose_array_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("odometry_motion_model/samples", 10);
    
};

void OdometryMotionModel::odomCallback(const nav_msgs::msg::Odometry &odom)
{
    //convert quaternion into euler angles
    tf2::Quaternion q(odom.pose.pose.orientation.x, odom.pose.pose.orientation.y, odom.pose.pose.orientation.z, 
        odom.pose.pose.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);

    //check for the first odometry message received
    if(is_first_odom_)
    {
        //update the support variables
        last_odom_x_ = odom.pose.pose.position.x;
        last_odom_y_ = odom.pose.pose.position.y;
        last_odom_theta_ = yaw;
        samples_.header.frame_id = odom.header.frame_id;
        is_first_odom_ = false;
        return;
    }


    //implementation of odometry motion model
    double odom_x_increment = odom.pose.pose.position.x - last_odom_x_;
    double odom_y_increment = odom.pose.pose.position.y - last_odom_y_;
    double odom_theta_increment = angle_diff(yaw, last_odom_theta_);

    double delta_rot1 = 0.0;

    if(sqrt(std::pow(odom_y_increment, 2) + std::pow(odom_x_increment, 2)) > 0.01)
    {
        delta_rot1 = angle_diff(atan2(odom_y_increment, odom_x_increment), last_odom_theta_);
    }
    double delta_transl = sqrt(std::pow(odom_y_increment, 2) + std::pow(odom_x_increment, 2));
    double delta_rot2 = angle_diff(odom_theta_increment, delta_rot1);

    //calculate the variances of the gaussian noises
    double rot1_variance = alpha1_ * delta_rot1 * delta_rot1 + alpha2_ * delta_transl * delta_transl;
    double transl_variance = alpha3_ * delta_transl * delta_transl + alpha4_ * (delta_rot1 + delta_rot2) * (delta_rot1 + delta_rot2);
    double rot2_variance = alpha1_ * delta_rot2 * delta_rot2 + alpha2_ * delta_transl * delta_transl;

    unsigned seed = std::chrono::system_clock::now().time_since_epoch().count();

    std::default_random_engine noise_generator(seed);

    // gaussian noises to model the noise that affects the elementary motions
    std::normal_distribution<double> rot1_noise(0.0, rot1_variance);
    std::normal_distribution<double> transl_noise(0.0, transl_variance);
    std::normal_distribution<double> rot2_noise(0.0, rot2_variance);

    //iterate over each pose in the PoseArray
    for (auto & sample : samples_.poses)
    {
        //calculate the noise free elementary motion components 
        double delta_rot1_draw = angle_diff(delta_rot1, rot1_noise(noise_generator));
        double delta_tansl_draw = delta_transl - transl_noise(noise_generator);
        double delta_rot2_draw = angle_diff(delta_rot2, rot2_noise(noise_generator));

        //fetch the orientation in quaternion and convert it into euler's angles
        tf2::Quaternion sample_q(sample.orientation.x, sample.orientation.y, sample.orientation.z, sample.orientation.w);
        tf2::Matrix3x3 sample_m(sample_q);
        double sample_roll, sample_pitch, sample_yaw;
        sample_m.getRPY(sample_roll, sample_pitch, sample_yaw);

        //update
        sample.position.x += delta_tansl_draw * std::cos(sample_yaw + delta_rot1_draw);
        sample.position.y += delta_tansl_draw * std::sin(sample_yaw + delta_rot1_draw);
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, sample_yaw + delta_rot1_draw + delta_rot2_draw);
        sample.orientation.x = q.getX();
        sample.orientation.y = q.getY();
        sample.orientation.z = q.getZ();
        sample.orientation.w = q.getW();
        
    }

    //update the support variables
    last_odom_x_ = odom.pose.pose.position.x;
    last_odom_y_ = odom.pose.pose.position.y;
    last_odom_theta_ = yaw;

    //publish the PoseArray via the publisher
    pose_array_pub_->publish(samples_);

    

}


int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<OdometryMotionModel>("odometry_motion_model");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;

}