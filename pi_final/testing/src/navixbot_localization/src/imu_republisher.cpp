#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

using namespace std::chrono_literals; //for the definition of 1s

rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;  

void imuCallback(const sensor_msgs::msg::Imu &imu)
{
    sensor_msgs::msg::Imu new_imu;
    new_imu = imu;
    new_imu.header.frame_id = "base_footprint_ekf"; //just change the frame_id to base_footprint_ekf and republish
    imu_pub->publish(new_imu);
}



int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("imu_republisher_node");
    rclcpp::sleep_for(1s);

    imu_pub = node->create_publisher<sensor_msgs::msg::Imu>("imu_ekf", 10);
    imu_sub = node->create_subscription<sensor_msgs::msg::Imu>("imu/out", 10, imuCallback);


    rclcpp::spin(node);
    rclcpp::shutdown();


    return 0;
}
