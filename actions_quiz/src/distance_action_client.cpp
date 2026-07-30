#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "actions_quiz_msg/action/distance.hpp"

using namespace std::placeholders;

class DistanceActionClient : public rclcpp::Node {
public:
  using Distance = actions_quiz_msg::action::Distance;
  using GoalHandleDistance = rclcpp_action::ClientGoalHandle<Distance>;

  DistanceActionClient() : Node("distance_action_client") {
    client_ = rclcpp_action::create_client<Distance>(this, "/distance_as");
  }

  void send_goal() {
    if (!client_->wait_for_action_server(std::chrono::seconds(10))) {
      RCLCPP_ERROR(get_logger(), "Action server /distance_as not available.");
      rclcpp::shutdown();
      return;
    }

    auto goal = Distance::Goal();
    goal.x = 8.3;
    goal.y = -2.2;
    goal.yaw = -0.2;

    RCLCPP_INFO(get_logger(), "Sending goal: x=%.2f y=%.2f yaw=%.2f", goal.x, goal.y, goal.yaw);

    auto opts = rclcpp_action::Client<Distance>::SendGoalOptions();
    opts.feedback_callback = std::bind(&DistanceActionClient::feedback_cb, this, _1, _2);
    opts.result_callback = std::bind(&DistanceActionClient::result_cb, this, _1);

    client_->async_send_goal(goal, opts);
  }

private:
  void feedback_cb(GoalHandleDistance::SharedPtr,
                   const std::shared_ptr<const Distance::Feedback> feedback) {
    RCLCPP_INFO(get_logger(), "Distance left: %.2f m", feedback->distance_left);
  }

  void result_cb(const GoalHandleDistance::WrappedResult &result) {
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_INFO(get_logger(), "Success: %s | Distance traveled: %.2f m",
                  result.result->success ? "true" : "false",
                  result.result->distance_traveled);
    } else {
      RCLCPP_ERROR(get_logger(), "Action did not succeed.");
    }
    rclcpp::shutdown();
  }

  rclcpp_action::Client<Distance>::SharedPtr client_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DistanceActionClient>();
  node->send_goal();
  rclcpp::spin(node);
  return 0;
}