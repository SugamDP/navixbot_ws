#include <algorithm>
#include "navixbot_motion/pure_pursuit.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "nav2_util/node_utils.hpp"

namespace navixbot_motion
{

void PurePursuit::configure(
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

    nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".look_ahead_distance", rclcpp::ParameterValue(0.5));
    nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".max_linear_velocity", rclcpp::ParameterValue(0.3));
    nav2_util::declare_parameter_if_not_declared(node, plugin_name_ + ".max_angular_velocity", rclcpp::ParameterValue(1.0));

    node->get_parameter(plugin_name_ + ".look_ahead_distance", look_ahead_distance_);
    node->get_parameter(plugin_name_ + ".max_linear_velocity", max_linear_velocity_);
    node->get_parameter(plugin_name_ + ".max_angular_velocity", max_angular_velocity_);

    carrot_pose_pub_ = node->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/pure_pursuit/carrot_pose", 10);   

}
    
void PurePursuit::cleanup()
{
    RCLCPP_INFO(logger_, "Cleaning up plugin PurePursuit");
    carrot_pose_pub_.reset();
}

void PurePursuit::activate()
{
    RCLCPP_INFO(logger_, "Activating plugin PurePursuit");
}

void PurePursuit::deactivate()
{
    RCLCPP_INFO(logger_, "Deactivating plugin PurePursuit");
}

void PurePursuit::setPlan(const nav_msgs::msg::Path & path)
{
    global_plan_ = path;
}

geometry_msgs::msg::TwistStamped PurePursuit::computeVelocityCommands(const geometry_msgs::msg::PoseStamped & robot_pose, 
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

    //obtain the carrot_pose to be reached by the robot 
    auto carrot_pose = getCarrotPose(robot_pose);

    //publish the carrot pose
    carrot_pose_pub_->publish(carrot_pose);

    //compute the tf corresponding to the robot_pose_stamped and carrot_pose (PoseStamped -> tf)
    tf2::Transform robot_tf, carrot_pose_tf, carrot_pose_robot_tf;
    tf2::fromMsg(robot_pose.pose, robot_tf);
    tf2::fromMsg(carrot_pose.pose, carrot_pose_tf);

    //compute the required tf to reach next_pose_tf from robot_tf
    carrot_pose_robot_tf = robot_tf.inverse() * carrot_pose_tf;

    //convert it into Pose Msg 
    tf2::toMsg(carrot_pose_robot_tf, carrot_pose.pose);

    //call the function that returns the curvature of the arc joining the pose of the robot and the carrot
    double curvature = getCurvature(carrot_pose.pose);

    //compute the required cmd_vel
    cmd_vel.twist.linear.x = max_linear_velocity_;
    cmd_vel.twist.angular.z = curvature * max_angular_velocity_;

    return cmd_vel;

}

void PurePursuit::setSpeedLimit(const double &, const bool &)
{
}

bool PurePursuit::transformPlan(const std::string & frame)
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

geometry_msgs::msg::PoseStamped PurePursuit::getCarrotPose(const geometry_msgs::msg::PoseStamped & robot_pose)
{
    geometry_msgs::msg::PoseStamped carrot_pose = global_plan_.poses.back(); //initialize to the last pose along the Path(Destination)

    //iterate in reverse order till we obtain the required pose with distance less than the step size
    for(auto pose_it = global_plan_.poses.rbegin(); pose_it != global_plan_.poses.rend(); ++pose_it)
    {
        double dx = pose_it->pose.position.x - robot_pose.pose.position.x;
        double dy = pose_it->pose.position.y - robot_pose.pose.position.y;
        double distance = std::sqrt(dx * dx + dy * dy); //compute the Eucleidian Distance
        if (distance > look_ahead_distance_)
        {
            carrot_pose = *pose_it;
        }
        else
        {
            break; //found the carrot pose 
        }
    }
    return carrot_pose;
}

double PurePursuit::getCurvature(const geometry_msgs::msg::Pose & carrot_pose)
{
    double L = (carrot_pose.position.x * carrot_pose.position.x) + (carrot_pose.position.y * carrot_pose.position.y);
    //avoid division by number too small
    if (L > 0.001)
    {
        return 2.0 * carrot_pose.position.y / L;
    }
    else
    {
        return 0.0;
    }
    
}

}

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(navixbot_motion::PurePursuit, nav2_core::Controller)
