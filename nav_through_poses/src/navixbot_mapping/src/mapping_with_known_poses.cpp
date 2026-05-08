#include "navixbot_mapping/mapping_with_known_poses.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/utils.h"

using namespace std::placeholders;

namespace navixbot_mapping
{

//utility function to convert the coordinates from computed Transform to a Pose on the Map
Pose coordinatesToPose(const double px, const double py, const nav_msgs::msg::MapMetaData & map_info)
{

    Pose pose;
    pose.x = std::round((px - map_info.origin.position.x) / map_info.resolution);
    pose.y = std::round((py - map_info.origin.position.y) / map_info.resolution);
    return pose;
}

//utility function to check if the pose is actually on the map
bool poseOnMap(const Pose & pose, const nav_msgs::msg::MapMetaData & map_info)
{
    return pose.x < static_cast<int>(map_info.width) && pose.x >=0 &&
        pose.y < static_cast<int>(map_info.height) && pose.y >=0;
}

//utility function to convert the pose to actual cell (storage format)
unsigned int poseToCell(const Pose & pose, const nav_msgs::msg::MapMetaData & map_info)
{
    return map_info.width * pose.y + pose.x;
}

//Bresehman's line drawing algorithm to find the vector of poses within the start and end pose
std::vector<Pose> bresenham(const Pose &start, const Pose &end)
{
    std::vector<Pose> line;

    int dx = end.x - start.x;
    int dy = end.y - start.y;
    int xsign = dx > 0 ? 1 : -1;
    int ysign = dy > 0 ? 1 : -1;

    dx = std::abs(dx);
    dy = std::abs(dy);

    int xx, xy, yx, yy;

    if (dx > dy)
    {
        xx = xsign;
        xy = 0;
        yx = 0;
        yy = ysign;
    }
    else
    {
        int tmp = dx;
        dx = dy;
        dy = tmp;
        xx = 0;
        xy = ysign;
        yx = xsign;
        yy = 0;
    }

    int D = 2 * dy - dx;
    int y = 0;

    line.reserve(dx + 1);

    for (int i = 0; i < dx + 1; i++)
    {
        line.emplace_back(
            Pose(
                start.x + i * xx + y * yx,
                start.y + i * xy + y * yy
            )
        );

        if (D >= 0)
        {
            y++;
            D -= 2 * dx;
        }

        D += 2 * dy;
    }

    return line;
}

//implementation of inverse sensor model
std::vector<std::pair<Pose, double>>inverseSensorModel(const Pose &p_robot, const Pose &p_beam)
{
    //define a vector to store the cell and occupany value pairs
    std::vector<std::pair<Pose, double>> occ_values;

    //store the vector of poses returned from bresenham function
    std::vector<Pose> line = bresenham(p_robot, p_beam);
    
    occ_values.reserve(line.size());//reserve the size as required(poses returned by bresenham function)

    //for all cells except for the last one (calculated by BLA), they are free cells 
    for (size_t i = 0; i < line.size() - 1u; i++)
    {
        occ_values.emplace_back(std::pair<Pose, double>(line.at(i), FREE_PROB));
    }

    occ_values.emplace_back(std::pair<Pose, double>(line.back(), OCC_PROB)); //mark the last cell as occupied(p_beam)
    return occ_values; //return the vector of poses, and unsigned int (occupancy value)
}

//convert probability to logodds notation
double prob2logodds(double p)
{
    return std::log(p / (1 - p));
}

//convert back from logodds notation 
double logodds2prob(double l)
{
    return 1 - (1 / (1 + std::exp(l)));
}

MappingWithKnownPoses::MappingWithKnownPoses(const std::string & name) : Node(name)
{
    //define parameters to configure the map
    declare_parameter<double>("width", 50.0);
    declare_parameter<double>("height", 50.0);
    declare_parameter<double>("resolution", 0.1);

    //fetch the runtime values of the parameters
    double width = get_parameter("width").as_double();
    double height = get_parameter("height").as_double();
    map_.info.resolution = get_parameter("resolution").as_double(); //directly assign
    
    map_.info.width = std::round(width / map_.info.resolution); //no of grids
    map_.info.height = std::round(height / map_.info.resolution);

    //set the origin i.e. {0, 0} exactly on the centre, default is the top right corner
    map_.info.origin.position.x = - std::round(width / 2.0);
    map_.info.origin.position.y = - std::round(height / 2.0);

    //set the frame id to odom ref frame
    map_.header.frame_id = "odom";
    map_.data = std::vector<int8_t>(map_.info.width * map_.info.height, -1); //initialize all the grids to unkown

    //initialize probability_map_ vector with size = height * width (grids) to PRIOR_PROB(convert to logodds)
    probability_map_ = std::vector<double>(map_.info.height * map_.info.width, prob2logodds(PRIOR_PROB));

    //initialize the publisher and subscriber
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("map", 1);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "scan", 10, std::bind(&MappingWithKnownPoses::scanCallback, this, _1));
    
    //initialize the timer and the timerCallback
    timer_ = create_wall_timer(std::chrono::seconds(1), std::bind(&MappingWithKnownPoses::timerCallback, this));


    //initialize the transform buffer and listener
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

void MappingWithKnownPoses::scanCallback(const sensor_msgs::msg::LaserScan & scan)
{
    geometry_msgs::msg::TransformStamped t; //to store the computed Transform (TransformStamped)
    //try to find the transform between the frame_id of the map and the scan

    try
    {
        t = tf_buffer_->lookupTransform(map_.header.frame_id, scan.header.frame_id, tf2::TimePointZero);
    }
    catch(const tf2::TransformException & exc)
    {
        RCLCPP_ERROR(get_logger(), "Unable to transform between /odom and /base_footprint");
        return;
    }

    //convert the robot position in real world to cell/grid in the map
    Pose robot_p = coordinatesToPose(t.transform.translation.x, t.transform.translation.y, map_.info);

    //check if the pose is actually on the map
    if(!poseOnMap(robot_p, map_.info))
    {
        RCLCPP_ERROR(get_logger(), "The robot is out of the Map");
        return;
    }

    //find the orientation of laser_frame with respect to the map_frame(odom)
    tf2::Quaternion q(t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw); //we are concerned only with the yaw


    //iterate through all the readings of the laser scan
    for(size_t i = 0; i < scan.ranges.size(); i++)
    {
        //find the angle (angle of the current reading with respect to the link_frame) + yaw)
        double angle = scan.angle_min + (i * scan.angle_increment) + yaw;

        //find the coordinates of the scan reading with respect to the laser_frame
        double px = scan.ranges.at(i) * cos(angle);
        double py = scan.ranges.at(i) * sin(angle);

        //find the coordinates of the scan reading with respect to the map_frame(odom)
        px += t.transform.translation.x;
        py += t.transform.translation.y;

        //find the pose of the beam on the map via the position on the real world
        Pose beam_p = coordinatesToPose(px, py, map_.info);

        //check if the beam is on a grid on the map
        if(!poseOnMap(beam_p, map_.info))
        {
            continue;
        }

        std::vector<std::pair<Pose, double>> poses = inverseSensorModel(robot_p, beam_p);

        // interate over each pose in poses vector 
        for (const auto & pose : poses)
        {
            if(poseOnMap(pose.first, map_.info)) //pose.first is basically the pose field in the vector, check if it lies on the map
            {
                unsigned int cell = poseToCell(pose.first, map_.info); //convert to the corresponding cell

                //use the probabilistic occupany map equation
                probability_map_.at(cell) += prob2logodds(pose.second) - prob2logodds(PRIOR_PROB);
            }
        }
    }

}

void MappingWithKnownPoses::timerCallback()
{
    map_.header.stamp = get_clock()->now();//assign the current time

    //now, convert the probablities of each cell stored in probablity_map_ to probablity notation and multiply by 100 to get the actual
    //occupany value and assign it to each cell of the map
    //usage of a lambda function
    std::transform(probability_map_.begin(), probability_map_.end(), map_.data.begin(), [](double value){
        return logodds2prob(value) * 100;
    });
    map_pub_->publish(map_); //publish the OccupancyGrid
}

}

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<navixbot_mapping::MappingWithKnownPoses>("mapping_with_known_poses");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}