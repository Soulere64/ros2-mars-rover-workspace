#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "actions_quiz_msg/action/distance.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/float64.hpp"
#include "tf2/LinearMath/Quaternion.h"

using namespace std::chrono_literals;
using namespace std::placeholders;

class DistanceActionServer : public rclcpp::Node {
public:
  using Distance = actions_quiz_msg::action::Distance;
  using GoalHandleDistance = rclcpp_action::ServerGoalHandle<Distance>;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  DistanceActionServer() : Node("distance_action_server") {
    action_server_ = rclcpp_action::create_server<Distance>(
        this, "/distance_as",
        std::bind(&DistanceActionServer::handle_goal, this, _1, _2),
        std::bind(&DistanceActionServer::handle_cancel, this, _1),
        std::bind(&DistanceActionServer::handle_accepted, this, _1));

    nav_client_ =
        rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    distance_left_pub_ =
        create_publisher<std_msgs::msg::Float64>("/distance_left", 10);
    distance_traveled_pub_ =
        create_publisher<std_msgs::msg::Float64>("/distance_traveled", 10);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, std::bind(&DistanceActionServer::odom_callback, this, _1));

    RCLCPP_INFO(get_logger(), "Distance action server ready on /distance_as");
  }

private:
  rclcpp_action::GoalResponse
  handle_goal(const rclcpp_action::GoalUUID &,
              std::shared_ptr<const Distance::Goal> goal) {
    RCLCPP_INFO(get_logger(), "Received goal: x=%.2f y=%.2f yaw=%.2f", goal->x,
                goal->y, goal->yaw);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse
  handle_cancel(const std::shared_ptr<GoalHandleDistance>) {
    RCLCPP_INFO(get_logger(), "Cancel requested.");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleDistance> goal_handle) {
    std::thread{std::bind(&DistanceActionServer::execute, this, _1),
                goal_handle}
        .detach();
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;

    if (tracking_ && have_last_) {
      total_distance_ += std::hypot(x - last_x_, y - last_y_);
    }
    last_x_ = x;
    last_y_ = y;
    cur_x_ = x;
    cur_y_ = y;
    have_last_ = true;
  }

  void execute(const std::shared_ptr<GoalHandleDistance> goal_handle) {
    const auto goal = goal_handle->get_goal();

    {
      std::lock_guard<std::mutex> lock(mutex_);
      total_distance_ = 0.0;
      have_last_ = false;
      tracking_ = true;
    }

    if (!nav_client_->wait_for_action_server(10s)) {
      RCLCPP_ERROR(get_logger(), "nav2 (navigate_to_pose) not available.");
      auto result = std::make_shared<Distance::Result>();
      result->success = false;
      result->distance_traveled = 0.0;
      goal_handle->abort(result);
      return;
    }

    NavigateToPose::Goal nav_goal;
    nav_goal.pose.header.frame_id = "map";
    nav_goal.pose.header.stamp = now();
    nav_goal.pose.pose.position.x = goal->x;
    nav_goal.pose.pose.position.y = goal->y;
    nav_goal.pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, goal->yaw);
    nav_goal.pose.pose.orientation.x = q.x();
    nav_goal.pose.pose.orientation.y = q.y();
    nav_goal.pose.pose.orientation.z = q.z();
    nav_goal.pose.pose.orientation.w = q.w();

    nav_done_ = false;
    nav_succeeded_ = false;

    auto opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    opts.result_callback = [this](const GoalHandleNav::WrappedResult &r) {
      nav_succeeded_ = (r.code == rclcpp_action::ResultCode::SUCCEEDED);
      nav_done_ = true;
    };

    nav_client_->async_send_goal(nav_goal, opts);
    RCLCPP_INFO(get_logger(), "Nav2 goal sent. Navigating...");

    auto feedback = std::make_shared<Distance::Feedback>();
    rclcpp::Rate rate(5);

    while (rclcpp::ok() && !nav_done_) {
      double dx, dy;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        dx = goal->x - cur_x_;
        dy = goal->y - cur_y_;
      }
      double distance_left = std::hypot(dx, dy);

      feedback->distance_left = distance_left;
      goal_handle->publish_feedback(feedback);

      std_msgs::msg::Float64 msg_left;
      msg_left.data = distance_left;
      distance_left_pub_->publish(msg_left);

      rate.sleep();
    }

    double traveled;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      tracking_ = false;
      traveled = total_distance_;
    }

    std_msgs::msg::Float64 msg_trav;
    msg_trav.data = traveled;
    distance_traveled_pub_->publish(msg_trav);

    auto result = std::make_shared<Distance::Result>();
    result->success = true;
    result->distance_traveled = traveled;

    if (rclcpp::ok()) {
      goal_handle->succeed(result);
      RCLCPP_INFO(get_logger(), "Goal done. Distance traveled: %.2f m",
                  traveled);
    }
  }

  rclcpp_action::Server<Distance>::SharedPtr action_server_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr distance_left_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr distance_traveled_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  std::mutex mutex_;
  double cur_x_ = 0.0;
  double cur_y_ = 0.0;
  double last_x_ = 0.0;
  double last_y_ = 0.0;
  double total_distance_ = 0.0;
  bool have_last_ = false;
  bool tracking_ = false;

  std::atomic<bool> nav_done_{false};
  std::atomic<bool> nav_succeeded_{false};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DistanceActionServer>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}