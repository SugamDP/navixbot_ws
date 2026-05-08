#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
using std::placeholders::_1;

class TrajectoryDrawerReal : public rclcpp::Node
{
public:
    TrajectoryDrawerReal() : Node("trajectory_drawer_real")
    {
        declare_parameter<std::string>("odom_topic", "navixbot_controller/odom");
        std::string odom_topic = get_parameter("odom_topic").as_string();

        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            odom_topic, 10, std::bind(&TrajectoryDrawerReal::odometryCallback, this, _1));
        
        trajectory_pub_ = create_publisher<nav_msgs::msg::Path>("navixbot_controller/trajectory", 10);
    }

private:
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
    nav_msgs::msg::Path trajectory_;

    void odometryCallback(const nav_msgs::msg::Odometry &msg)
    {
        trajectory_.header.frame_id = msg.header.frame_id;
        trajectory_.header.stamp = this->now(); // use real-time

        geometry_msgs::msg::PoseStamped curr_pose;
        curr_pose.header.frame_id = msg.header.frame_id;
        curr_pose.header.stamp = this->now(); // use real-time
        curr_pose.pose = msg.pose.pose;

        trajectory_.poses.push_back(curr_pose);
        trajectory_pub_->publish(trajectory_);
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TrajectoryDrawerReal>());
    rclcpp::shutdown();
    return 0;
}
