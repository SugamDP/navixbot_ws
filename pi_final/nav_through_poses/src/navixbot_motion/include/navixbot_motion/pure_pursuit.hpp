#ifndef PURE_PURSUIT_HPP
#define PURE_PURSUIT_HPP

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "nav2_core/controller.hpp"


namespace navixbot_motion
{
class PurePursuit : public nav2_core::Controller
{
public:
    PurePursuit() = default;
    ~PurePursuit() = default;

    void configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name, 
        std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
    
    void cleanup() override;
    void activate() override;
    void deactivate() override;

    geometry_msgs::msg::TwistStamped computeVelocityCommands(const geometry_msgs::msg::PoseStamped & robot_pose, 
        const geometry_msgs::msg::Twist & velocity, 
        nav2_core::GoalChecker * goal_checker) override;

    void setPlan(const nav_msgs::msg::Path & path) override;
    void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:

    //publisher to publish the carrot pose 
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr carrot_pose_pub_;

    //parameters 
    double look_ahead_distance_;
    double max_linear_velocity_;
    double max_angular_velocity_;

    //store the global plan received
    nav_msgs::msg::Path global_plan_;

    std::string plugin_name_;
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
    rclcpp::Logger logger_{rclcpp::get_logger("PurePursuit")};
    rclcpp::Clock::SharedPtr clock_;
    rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
    std::shared_ptr<tf2_ros::Buffer> tf_;

    //function to transform the Global Plan with respect to the specified reference frame
    bool transformPlan(const std::string & frame);

    //function to return the carrot pose that the robot will try to reach via the Pure Pursuit Motion Controller
    geometry_msgs::msg::PoseStamped getCarrotPose(const geometry_msgs::msg::PoseStamped & robot_pose);

    //functino to return the curvature of the arc that connects the current pose of the robot and the carrot pose
    double getCurvature(const geometry_msgs::msg::Pose & carrot_pose);



};
}

#endif 