#ifndef A_STAR_PLANNER_HPP
#define A_STAR_PLANNER_HPP

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "nav2_core/global_planner.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"

#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/smooth_path.hpp"


namespace navixbot_planning
{

//struc to represent the nodes abstractly (grids)
struct GraphNode
{
    int x;
    int y;
    int cost;
    double heuristic;
    std::shared_ptr<GraphNode> prev; 

    GraphNode(int in_x, int in_y) : x(in_x), y(in_y), cost(0)
    {
    }

    GraphNode() : GraphNode(0, 0) //redirect with 0 values
    {
    }

    //overloaded > operator used by Priority Queue
    bool operator>(const GraphNode & other) const
    {
        return cost + heuristic > other.cost + other.heuristic;
    }

    bool operator==(const GraphNode & other) const
    {
        return x == other.x && y == other.y;
    }

    GraphNode operator+(std::pair<int, int> const & other)
    {
        GraphNode res(x + other.first, y + other.second);
        return res;
    }


};

class AStarPlanner : public nav2_core::GlobalPlanner
{
public:
    AStarPlanner() = default;
    ~AStarPlanner() = default;

    //override the configure function inherited from the GlobalPlanner class     
    void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name, 
    std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

    void cleanup() override;
    void activate() override;
    void deactivate() override;

    nav_msgs::msg::Path createPlan(
        const geometry_msgs::msg::PoseStamped & start, 
        const geometry_msgs::msg::PoseStamped & goal, 
        std::function<bool()> cancel_checker) override;

private:
    
    std::shared_ptr<tf2_ros::Buffer> tf_;
    nav2_util::LifecycleNode::SharedPtr node_;
    nav2_costmap_2d::Costmap2D * costmap_;
    std::string global_frame_, name_;

    //client to send Path to the Smoother Server
    rclcpp_action::Client<nav2_msgs::action::SmoothPath>::SharedPtr smooth_client_;

    //function to convert world coordinates to grid on the OccupancyGrid
    GraphNode worldToGrid(const geometry_msgs::msg::Pose & pose);

    //function to convert back the grid to world coordinates
    geometry_msgs::msg::Pose gridToWorld(const GraphNode & node);

    //fucntion to check it the grid is on the OccupancyGrid
    bool poseOnMap(const GraphNode & node);

    //function to return the cell corresponding to the grid
    unsigned int poseToCell(const GraphNode & node);

    //function to compute the heuristic
    double manhattanDistance(const GraphNode & node, const GraphNode & goal_node);

    //function to compute the path
    nav_msgs::msg::Path plan(const geometry_msgs::msg::Pose & start, const geometry_msgs::msg::Pose & goal);


};
}

#endif