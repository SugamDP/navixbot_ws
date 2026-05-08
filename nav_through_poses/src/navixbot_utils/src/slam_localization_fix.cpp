#include <memory>
#include <fstream>
#include <cmath>
#include <iomanip>
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"

class TrajectoryLogger : public rclcpp::Node {
public:
  TrajectoryLogger() : Node("trajectory_logger"),
                       tf_buffer_(this->get_clock()),
                       tf_listener_(tf_buffer_),
                       first_sample_(true),
                       total_map_distance_(0.0),
                       total_odom_distance_(0.0) {

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&TrajectoryLogger::process, this));

    csv_file_.open("trajectory_results.csv");
    csv_file_ << "timestamp,map_x,map_y,map_yaw_deg,odom_x,odom_y,odom_yaw_deg\n";

    RCLCPP_INFO(this->get_logger(), "🚀 Trajectory Logger Started.");
  }

  ~TrajectoryLogger() {
    if (csv_file_.is_open()) csv_file_.close();

    if (!first_sample_) {
      // 1. Calculate ATE relative to starting point for both
      double slam_ate_from_start = std::hypot(last_map_x_ - start_map_x_, last_map_y_ - start_map_y_);
      double odom_ate_from_start = std::hypot(last_odom_x_ - start_odom_x_, last_odom_y_ - start_odom_y_);

      // 2. Final Drift (Classical ATE: distance between SLAM and Odom belief)
      double final_drift = std::sqrt(
        std::pow(last_map_x_ - last_odom_x_, 2) +
        std::pow(last_map_y_ - last_odom_y_, 2)
      );

      // 3. Final heading errors (relative to start)
      double final_heading_map = normalize_angle_deg((last_map_yaw_ - start_map_yaw_) * 180.0 / M_PI);
      double final_heading_odom = normalize_angle_deg((last_odom_yaw_ - start_odom_yaw_) * 180.0 / M_PI);

      // Formal Terminal Output
      std::cout << "\n" << std::string(50, '=') << std::endl;
      std::cout << "          FINAL TRAJECTORY ANALYSIS REPORT" << std::endl;
      std::cout << std::string(50, '=') << std::endl;
      std::cout << std::fixed << std::setprecision(4);
      
      std::cout << "📍 DISPLACEMENT FROM START (ATE):" << std::endl;
      std::cout << "   ✅ SLAM Corrected ATE:    " << slam_ate_from_start << " m" << std::endl;
      std::cout << "   ✅ Raw Odometry ATE:      " << odom_ate_from_start << " m" << std::endl;
      std::cout << "   ⚠️  Final Drift Gap:       " << final_drift << " m" << std::endl;

      std::cout << "\n📐 HEADING CHANGE FROM START:" << std::endl;
      std::cout << "   ✅ SLAM Yaw Change:       " << final_heading_map << " deg" << std::endl;
      std::cout << "   ✅ Odom Yaw Change:       " << final_heading_odom << " deg" << std::endl;
      
      std::cout << "\n🛣️  TOTAL TRAVERSED DISTANCE:" << std::endl;
      std::cout << "   ✅ Total Path (SLAM):     " << total_map_distance_ << " m" << std::endl;
      std::cout << "   ✅ Total Path (Odom):     " << total_odom_distance_ << " m" << std::endl;
      std::cout << std::string(50, '=') << "\n" << std::endl;
    }
  }

private:
  void process() {
    try {
      auto tf_map = tf_buffer_.lookupTransform("map", "base_footprint", tf2::TimePointZero);
      auto tf_odom = tf_buffer_.lookupTransform("odom", "base_footprint", tf2::TimePointZero);

      double map_x = tf_map.transform.translation.x;
      double map_y = tf_map.transform.translation.y;
      double odom_x = tf_odom.transform.translation.x;
      double odom_y = tf_odom.transform.translation.y;

      // Extract Angles
      tf2::Quaternion q_map(tf_map.transform.rotation.x, tf_map.transform.rotation.y,
                            tf_map.transform.rotation.z, tf_map.transform.rotation.w);
      double r, p, yaw_map;
      tf2::Matrix3x3(q_map).getRPY(r, p, yaw_map);

      tf2::Quaternion q_odom(tf_odom.transform.rotation.x, tf_odom.transform.rotation.y,
                             tf_odom.transform.rotation.z, tf_odom.transform.rotation.w);
      double yaw_odom;
      tf2::Matrix3x3(q_odom).getRPY(r, p, yaw_odom);

      if (first_sample_) {
        // Record starting poses
        start_map_x_ = map_x;
        start_map_y_ = map_y;
        start_odom_x_ = odom_x;
        start_odom_y_ = odom_y;
        start_map_yaw_ = yaw_map;
        start_odom_yaw_ = yaw_odom;
        
        last_map_x_ = map_x;
        last_map_y_ = map_y;
        last_odom_x_ = odom_x;
        last_odom_y_ = odom_y;
        
        first_sample_ = false;
        RCLCPP_INFO(this->get_logger(), "📌 Initial Pose Recorded.");
      } else {
        total_map_distance_ += std::hypot(map_x - last_map_x_, map_y - last_map_y_);
        total_odom_distance_ += std::hypot(odom_x - last_odom_x_, odom_y - last_odom_y_);
      }

      // Log to CSV
      csv_file_ << this->now().seconds() << ","
                << map_x << "," << map_y << "," << yaw_map * 180.0 / M_PI << ","
                << odom_x << "," << odom_y << "," << yaw_odom * 180.0 / M_PI << "\n";
      csv_file_.flush();

      last_map_x_ = map_x; last_map_y_ = map_y; last_map_yaw_ = yaw_map;
      last_odom_x_ = odom_x; last_odom_y_ = odom_y; last_odom_yaw_ = yaw_odom;

    } catch (tf2::TransformException &ex) {
      return;
    }
  }

  double normalize_angle_deg(double deg) {
    while (deg > 180.0) deg -= 360.0;
    while (deg < -180.0) deg += 360.0;
    return deg;
  }

  rclcpp::TimerBase::SharedPtr timer_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::ofstream csv_file_;

  bool first_sample_;
  double start_map_x_, start_map_y_, start_map_yaw_;
  double start_odom_x_, start_odom_y_, start_odom_yaw_;
  double last_map_x_, last_map_y_, last_map_yaw_;
  double last_odom_x_, last_odom_y_, last_odom_yaw_;
  double total_map_distance_, total_odom_distance_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrajectoryLogger>());
  rclcpp::shutdown();
  return 0;
}