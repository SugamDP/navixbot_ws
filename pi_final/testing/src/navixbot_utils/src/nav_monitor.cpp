#include <memory>
#include <fstream>
#include <cmath>
#include <limits>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"

struct ClosestPoint {
    double x;
    double y;
    double distance;
};

class NavMonitor : public rclcpp::Node {
public:
  NavMonitor() : Node("nav_monitor"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_) {
    
    plan_sub_ = this->create_subscription<nav_msgs::msg::Path>(
      "/plan", 10, std::bind(&NavMonitor::plan_callback, this, std::placeholders::_1));
    
    vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/navixbot_controller/cmd_vel", 10, std::bind(&NavMonitor::vel_callback, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&NavMonitor::process_metrics, this));
    
    csv_file_.open("nav_performance_results.csv");
    // Added planned_x and planned_y to the header
    csv_file_ << "timestamp,robot_x,robot_y,planned_x,planned_y,cte_error_m,lin_vel\n";
    
    RCLCPP_INFO(this->get_logger(), "🚀 Path Comparison Monitor Active.");
  }

  ~NavMonitor() { if (csv_file_.is_open()) csv_file_.close(); }

private:
  void plan_callback(const nav_msgs::msg::Path::SharedPtr msg) {
    latest_plan_ = msg;
    recording_started_ = false;
    goal_reached_ = false;
    RCLCPP_INFO(this->get_logger(), "📥 New Path Received.");
  }

  void vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    current_lin_vel_ = std::abs(msg->linear.x);
  }

  void process_metrics() {
    if (!latest_plan_ || latest_plan_->poses.empty() || goal_reached_) return;

    try {
      auto tf = tf_buffer_.lookupTransform("map", "base_footprint", tf2::TimePointZero);
      double rx = tf.transform.translation.x;
      double ry = tf.transform.translation.y;

      auto goal_pose = latest_plan_->poses.back().pose.position;
      double dist_to_goal = std::sqrt(std::pow(rx - goal_pose.x, 2) + std::pow(ry - goal_pose.y, 2));

      if (!recording_started_ && dist_to_goal > 0.1) {
          recording_started_ = true;
          RCLCPP_INFO(this->get_logger(), "▶️ Recording started.");
      }

      if (recording_started_) {
          // Find the specific point on the path the robot SHOULD be at
          ClosestPoint cp = find_closest_path_point(rx, ry);

          // Log both Actual (rx, ry) and Planned (cp.x, cp.y)
          csv_file_ << this->now().seconds() << "," 
                    << rx << "," << ry << "," 
                    << cp.x << "," << cp.y << "," 
                    << cp.distance << "," << current_lin_vel_ << "\n";

          if (dist_to_goal < 0.27 && current_lin_vel_ < 0.06) {
              goal_reached_ = true;
              RCLCPP_INFO(this->get_logger(), "🏁 Goal Reached. CSV Saved.");
              csv_file_.flush();
              csv_file_.close();
          }
      }
    } catch (tf2::TransformException & ex) { return; }
  }

  ClosestPoint find_closest_path_point(double rx, double ry) {
    double min_dist = std::numeric_limits<double>::max();
    ClosestPoint closest{0.0, 0.0, 0.0};

    for (const auto & pose : latest_plan_->poses) {
        double px = pose.pose.position.x;
        double py = pose.pose.position.y;
        double dist = std::sqrt(std::pow(rx - px, 2) + std::pow(ry - py, 2));
        if (dist < min_dist) {
            min_dist = dist;
            closest.x = px;
            closest.y = py;
            closest.distance = dist;
        }
    }
    return closest;
  }

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr vel_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  nav_msgs::msg::Path::SharedPtr latest_plan_;
  bool recording_started_ = false;
  bool goal_reached_ = false;
  double current_lin_vel_ = 0.0;
  std::ofstream csv_file_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NavMonitor>());
  rclcpp::shutdown();
  return 0;
}