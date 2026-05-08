#include <algorithm>
#include "navixbot_motion/pd_motion_planner.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "nav2_util/node_utils.hpp"

namespace navixbot_motion
{

void PDMotionPlanner::configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name, 
        std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
    node_ =  parent; 
    auto node = node_.lock();
    costmap_ros_ = costmap_ros;
    tf_ = tf;
    plugin_name_ = name;
    logger_ = node->get_logger();
    clock_ = node->get_clock();

    nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".kp", rclcpp::ParameterValue(2.0));
    nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".kd", rclcpp::ParameterValue(0.1));
    nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".max_linear_velocity", rclcpp::ParameterValue(0.3));
    nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".max_angular_velocity", rclcpp::ParameterValue(1.0));
    nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".step_size", rclcpp::ParameterValue(0.2));

    node->get_parameter(plugin_name_ + ".kp", kp_);
    node->get_parameter(plugin_name_ + ".kd", kd_);
    node->get_parameter(plugin_name_ + ".max_linear_velocity", max_linear_velocity_);
    node->get_parameter(plugin_name_ + ".max_angular_velocity", max_angular_velocity_);
    node->get_parameter(plugin_name_ + ".step_size", step_size_);

    next_pose_pub_ = node->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/pd/next_pose", 10);   

}

void PDMotionPlanner::cleanup()
{
    RCLCPP_INFO(logger_, "Cleaning up plugin PDMotionPlanner");
    next_pose_pub_.reset();
}

void PDMotionPlanner::activate()
{
    RCLCPP_INFO(logger_, "Activating plugin PDMotionPlanner");
    last_cycle_time_ = clock_->now();

}
void PDMotionPlanner::deactivate()
{
    RCLCPP_INFO(logger_, "Deactivating plugin PDMotionPlanner");
}

void PDMotionPlanner::setPlan(const nav_msgs::msg::Path & path)
{
    global_plan_ = path;
}

geometry_msgs::msg::TwistStamped PDMotionPlanner::computeVelocityCommands(const geometry_msgs::msg::PoseStamped & robot_pose, 
        const geometry_msgs::msg::Twist &, 
        nav2_core::GoalChecker *)
{

    geometry_msgs::msg::TwistStamped cmd_vel;
    cmd_vel.header.frame_id = robot_pose.header.frame_id;

    //check if the plan is valid (vector of poses)
    if(global_plan_.poses.empty())
    {
        RCLCPP_ERROR(logger_, "Empty Plan!");
        return cmd_vel;
    }

    //perform the transformation of each pose in the Global Plan (express with respect to /odom)
    if(!transformPlan(robot_pose.header.frame_id))
    {
        RCLCPP_ERROR(logger_, "Unable to tranform Plan in robot's frame");
        return cmd_vel;
    }

    //obtain the next_pose to be reached by the robot 
    auto next_pose = getNextPose(robot_pose);

    //publish the next pose
    next_pose_pub_->publish(next_pose);

    //compute the tf corresponding to the robot_pose_stamped and next_pose (PoseStamped -> tf)
    tf2::Transform robot_tf, next_pose_tf, next_pose_robot_tf;
    tf2::fromMsg(robot_pose.pose, robot_tf);
    tf2::fromMsg(next_pose.pose, next_pose_tf);

    //compute the required tf to reach next_pose_tf from robot_tf
    next_pose_robot_tf = robot_tf.inverse() * next_pose_tf;

    //obtain the translations (errors) needed along x and y
    double linear_error = next_pose_robot_tf.getOrigin().getX();
    double angular_error = next_pose_robot_tf.getOrigin().getY();

    double dt = (clock_->now() - last_cycle_time_).seconds();
    double linear_error_derivative = (linear_error - prev_linear_error_) / dt;
    double angular_error_derivative = (angular_error - prev_angular_error_) / dt;

    //compute the required cmd_vel
    //bound to the limits
    cmd_vel.header.stamp = clock_->now();
    cmd_vel.twist.linear.x = std::clamp(kp_ * linear_error + kd_ * linear_error_derivative, -max_linear_velocity_, max_linear_velocity_);
    cmd_vel.twist.angular.z = std::clamp(kp_ * angular_error + kd_ * angular_error_derivative, -max_angular_velocity_, max_angular_velocity_);

    //update the support variables
    last_cycle_time_ = clock_->now();
    prev_linear_error_ = linear_error;
    prev_angular_error_ = angular_error;

    return cmd_vel;

}

bool PDMotionPlanner::transformPlan(const std::string & frame)
{
    if(global_plan_.header.frame_id == frame)
    {
        return true;
    }

    geometry_msgs::msg::TransformStamped transform;

    //try to compute the transform of the global Plan frame id with respect to the specified frame (odom)
    try
    {
        transform = tf_->lookupTransform(frame, global_plan_.header.frame_id, tf2::TimePointZero);
    }
    catch(tf2::LookupException & ex)
    {
        RCLCPP_ERROR_STREAM(logger_, 
        "Couldn't transform plan from frame " << global_plan_.header.frame_id << " to " << frame);
        return false;
    }

    //iterate over all poses in the Global Plan to apply the transformation
    for (auto & pose: global_plan_.poses)
    {
        //update all the poses via the tansform transformations
        tf2::doTransform(pose, pose, transform);
    }

    //update the frame id of the Global Plan
    global_plan_.header.frame_id = frame;
    return true;
    
}

geometry_msgs::msg::PoseStamped PDMotionPlanner::getNextPose(const geometry_msgs::msg::PoseStamped & robot_pose)
{
    auto next_pose = global_plan_.poses.back(); //initialize to the last pose along the Path(Destination)

    //iterate in reverse order till we obtain the required pose with distance less than the step size
    for(auto pose_it = global_plan_.poses.rbegin(); pose_it != global_plan_.poses.rend(); ++pose_it)
    {
        double dx = pose_it->pose.position.x - robot_pose.pose.position.x;
        double dy = pose_it->pose.position.y - robot_pose.pose.position.y;
        double distance = std::sqrt(dx * dx + dy * dy); //compute the Eucleidian Distance
        if (distance > step_size_)
        {
            next_pose = *pose_it;
        }
        else
        {
            break; //found the pose which satisfies the above condition, return it
        }
    }
    return next_pose;

}

void PDMotionPlanner::setSpeedLimit(const double &, const bool &)
{ 
}

}

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(navixbot_motion::PDMotionPlanner, nav2_core::Controller)
