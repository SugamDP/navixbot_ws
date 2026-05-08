#include <memory>
#include <chrono>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

class RVizPlannerTimer : public rclcpp::Node {
public:
  using ComputePath = nav2_msgs::action::ComputePathToPose;
  using GoalHandleComputePath = rclcpp_action::ClientGoalHandle<ComputePath>;

  RVizPlannerTimer() : Node("rviz_planner_timer_cpp") {
    // Subscriber for RViz "Publish Point"
    subscription_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
      "/clicked_point", 10, std::bind(&RVizPlannerTimer::topic_callback, this, std::placeholders::_1));

    // Action Client for Nav2 Planner
    this->client_ptr_ = rclcpp_action::create_client<ComputePath>(this, "compute_path_to_pose");

    RCLCPP_INFO(this->get_logger(), "🚀 Bulk Latency Node Active. Click points in RViz to measure.");
  }

private:
  void topic_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg) {
    // Record start time immediately upon receiving the click
    this->start_time_ = this->now();
    
    RCLCPP_INFO(this->get_logger(), "--------------------------------------------------");
    RCLCPP_INFO(this->get_logger(), "📍 New Target: x=%.2f, y=%.2f", msg->point.x, msg->point.y);

    if (!this->client_ptr_->wait_for_action_server(std::chrono::seconds(2))) {
      RCLCPP_ERROR(this->get_logger(), "Planner Action Server not available!");
      return;
    }

    auto goal_msg = ComputePath::Goal();
    goal_msg.goal.header.frame_id = "map";
    goal_msg.goal.header.stamp = this->now();
    goal_msg.goal.pose.position = msg->point;
    goal_msg.goal.pose.orientation.w = 1.0;

    auto send_goal_options = rclcpp_action::Client<ComputePath>::SendGoalOptions();
    
    // We only need the result_callback to calculate the final latency
    send_goal_options.result_callback = std::bind(&RVizPlannerTimer::result_callback, this, std::placeholders::_1);
    
    // Use async_send_goal - it returns a future, but we handle the outcome in result_callback
    this->client_ptr_->async_send_goal(goal_msg, send_goal_options);
  }

  void result_callback(const GoalHandleComputePath::WrappedResult & result) {
    auto end_time = this->now();
    double duration = (end_time - start_time_).nanoseconds() / 1e6; // Convert to ms

    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_INFO(this->get_logger(), "✅ Planning SUCCESS | Latency: **%.2f ms**", duration);
    } else {
      RCLCPP_WARN(this->get_logger(), "❌ Planning FAILED  | Latency: **%.2f ms**", duration);
    }
    RCLCPP_INFO(this->get_logger(), "Ready for next point...");
  }

  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr subscription_;
  rclcpp_action::Client<ComputePath>::SharedPtr client_ptr_;
  rclcpp::Time start_time_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RVizPlannerTimer>());
  rclcpp::shutdown();
  return 0;
}