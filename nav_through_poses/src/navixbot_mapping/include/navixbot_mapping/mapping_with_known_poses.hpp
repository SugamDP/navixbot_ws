#ifndef MAPPING_WITH_KNOWN_POSES_HPP
#define MAPPING_WITH_KNOWN_POSES_HPP

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"

namespace navixbot_mapping
{

inline const double PRIOR_PROB = 0.5;
inline const double OCC_PROB = 0.9;
inline const double FREE_PROB = 0.35;

struct Pose
{
    Pose() = default;
    Pose(const int px, const int py) : x(px), y(py){}
    int x;
    int y;
};


//utility functions
unsigned int poseToCell(const Pose & pose, const nav_msgs::msg::MapMetaData & map_info);

Pose coordinatesToPose(const double px, const double py, const nav_msgs::msg::MapMetaData & map_info);

bool poseOnMap(const Pose & pose, const nav_msgs::msg::MapMetaData & map_info);

//Bresenham's line drawing algorithm function
std::vector<Pose> bresenham(const Pose &start, const Pose &end);

//invserse sensor model function
std::vector<std::pair<Pose, double>>inverseSensorModel(const Pose &p_robot, const Pose &p_beam);

double prob2logodds(double p);

double logodds2prob(double l);


class MappingWithKnownPoses : public rclcpp::Node
{
public:
    MappingWithKnownPoses(const std::string & name);

private:
    //callback function for subscriber to the laser scans
    void scanCallback(const sensor_msgs::msg::LaserScan & scan);

    void timerCallback();//timer function to publish the OccupancyGrid Message

    nav_msgs::msg::OccupancyGrid map_;
    std::vector<double> probability_map_; //vector of double to store the probability of each cell

    //subscriber to subscribe to the laser scan messages
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    //subscriber to publish the Occupancy Grid 
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;

    //to create a timer for the timerCallback
    rclcpp::TimerBase::SharedPtr timer_;

    //create a unique pointer to the Buffer Object
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;


    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};




};
}








#endif