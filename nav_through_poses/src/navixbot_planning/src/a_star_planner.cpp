#include <queue>
#include "navixbot_planning/a_star_planner.hpp"
#include "rmw/qos_profiles.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

namespace navixbot_planning
{

void AStarPlanner::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name, 
    std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
    node_ = parent.lock();
    name_ = name;
    tf_ = tf;
    costmap_ = costmap_ros->getCostmap();
    global_frame_ = costmap_ros->getGlobalFrameID();

    //initialize the smooth client
    smooth_client_ = rclcpp_action::create_client<nav2_msgs::action::SmoothPath>(node_, "smooth_path");
    //wait for action server for 3 seconds
    if (!smooth_client_->wait_for_action_server(std::chrono::seconds(3)))
    {
        RCLCPP_ERROR(node_->get_logger(), "Action server not available after waiting");
    }
}

void AStarPlanner::cleanup()
{
    RCLCPP_INFO(node_->get_logger(), "Cleaning up %s of type AStarPlanner", name_.c_str());
}
void AStarPlanner::activate()
{
    RCLCPP_INFO(node_->get_logger(), "Activating %s of type AStarPlanner", name_.c_str());
}
void AStarPlanner::deactivate()
{
    RCLCPP_INFO(node_->get_logger(), "Deactivating %s of type AStarPlanner", name_.c_str());
}


nav_msgs::msg::Path AStarPlanner::createPlan(
        const geometry_msgs::msg::PoseStamped & start, 
        const geometry_msgs::msg::PoseStamped & goal, 
        std::function<bool()>)
{
    //vector to commpute the neighbours
    std::vector<std::pair<int, int>> explore_directions = {
        {-1, 0}, {1, 0}, {0, -1}, {0, 1}
    };

    // Priority Queue to keep track of the pending nodes, based on greater
    std::priority_queue<GraphNode, std::vector<GraphNode>, std::greater<GraphNode>> pending_nodes;
    
    //vector to keep track of the visited nodes
    std::vector<GraphNode> visited_nodes;

    GraphNode start_node = worldToGrid(start.pose);
    GraphNode goal_node = worldToGrid(goal.pose);
    start_node.heuristic = manhattanDistance(start_node, goal_node); //compute the heuristic for the start_node

    //push the node corresponding to the start pose (position of robot)
    pending_nodes.push(start_node);

    GraphNode active_node;

    while(!pending_nodes.empty() && rclcpp::ok())
    {
        active_node = pending_nodes.top(); //get the node with the highest priority
        pending_nodes.pop(); //remove from the priority queue

        //break if the goal is reached
        if (goal_node == active_node)
        {
            break;       
        }

        
        for (const auto & dir : explore_directions)
        {
            //compute the neighbouring grids
            GraphNode new_node = active_node + dir;

            //check if the neighbour grid is valid
            if(std::find(visited_nodes.begin(), visited_nodes.end(), new_node) == visited_nodes.end() && 
                poseOnMap(new_node) && costmap_->getCost(new_node.x, new_node.y) < 99)
            {
                new_node.cost = active_node.cost + 1 + costmap_->getCost(new_node.x, new_node.y); //update the cost
                new_node.heuristic = manhattanDistance(new_node, goal_node); //compute the heuristic
                new_node.prev = std::make_shared<GraphNode>(active_node); //set the parent
                pending_nodes.push(new_node); //push to the Priority Queue
                visited_nodes.push_back(new_node);
            }
        }
    }

    nav_msgs::msg::Path path; // vector of PoseStamped
    path.header.frame_id = global_frame_;
    //on termination of the above loop, active_node is the destination
    //so, we should back propagate

    while (active_node.prev && rclcpp::ok())
    {
        geometry_msgs::msg::Pose last_pose = gridToWorld(active_node);
        geometry_msgs::msg::PoseStamped last_pose_stamped; //Pose Stamped
        last_pose_stamped.header.frame_id = global_frame_;
        last_pose_stamped.pose = last_pose;
        path.poses.push_back(last_pose_stamped);
        active_node = *active_node.prev; //change to its parent
    }

    //we need to reverse the Path (source to destination)
    std::reverse(path.poses.begin(), path.poses.end());

    //define the Goal message to be sent to the Smoother Server
    nav2_msgs::action::SmoothPath::Goal path_smooth;
    path_smooth.path = path;
    path_smooth.check_for_collisions = false;
    path_smooth.smoother_id = "simple_smoother";
    path_smooth.max_smoothing_duration.sec = 10;
    auto future = smooth_client_->async_send_goal(path_smooth); //send goal asynchronously
    if (future.wait_for(std::chrono::seconds(3)) == std::future_status::ready)
    {
        //goal accepted
        auto goal_handle = future.get();
        if(goal_handle)
        {
            auto result_future = smooth_client_->async_get_result(goal_handle);
            if(result_future.wait_for(std::chrono::seconds(3)) == std::future_status::ready)
            {
                //result computed
                auto result_path = result_future.get();
                if (result_path.code == rclcpp_action::ResultCode::SUCCEEDED)
                {
                    path = result_path.result->path; //update to the smoothened path
                }
            }
        }
    }

    return path;

}

GraphNode AStarPlanner::worldToGrid(const geometry_msgs::msg::Pose & pose)
{
    int grid_x = static_cast<int>((pose.position.x - costmap_->getOriginX()) / costmap_->getResolution());
    int grid_y = static_cast<int>((pose.position.y - costmap_->getOriginY()) / costmap_->getResolution());
    return GraphNode(grid_x, grid_y);

}

bool AStarPlanner::poseOnMap(const GraphNode & node)
{
    return node.x >=0 && node.x < static_cast<int>(costmap_->getSizeInCellsX()) && 
        node.y >=0 && node.y < static_cast<int>(costmap_->getSizeInCellsY());
}

unsigned int AStarPlanner::poseToCell(const GraphNode & node)
{
    return node.y * costmap_->getSizeInCellsX() + node.x;
}

geometry_msgs::msg::Pose AStarPlanner::gridToWorld(const GraphNode & node)
{
    geometry_msgs::msg::Pose pose;
    pose.position.x = node.x * costmap_->getResolution() + costmap_->getOriginX();
    pose.position.y = node.y * costmap_->getResolution() + costmap_->getOriginY();
    return pose;
}

double AStarPlanner::manhattanDistance(const GraphNode & node, const GraphNode & goal_node)
{
    return abs(node.x - goal_node.x) + abs(node.y - goal_node.y); //manhattanDistance(heuristic)
}

}

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(navixbot_planning::AStarPlanner, nav2_core::GlobalPlanner)