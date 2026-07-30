#include <rclcpp/rclcpp.hpp>
#include <services_quiz_srv/srv/turn.hpp>
#include <chrono>
#include <memory>

using namespace std::chrono_literals;
using Turn = services_quiz_srv::srv::Turn;

class TurnClient : public rclcpp::Node {
public:
  TurnClient() : Node("turn_client") {
    client_ = this->create_client<Turn>("/turn");
    while (!client_->wait_for_service(1s)) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for service.");
        return;
      }
      RCLCPP_INFO(this->get_logger(), "Service /turn not available, waiting...");
    }
  }

  bool send_request() {
    auto request = std::make_shared<Turn::Request>();
    request->direction = "right";
    request->angular_velocity = 0.2;
    request->time = 10.0;

    auto future = client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), future) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_INFO(this->get_logger(), "Success: %s",
                  future.get()->success ? "true" : "false");
      return true;
    } else {
      RCLCPP_ERROR(this->get_logger(), "Failed to call /turn");
      return false;
    }
  }

private:
  rclcpp::Client<Turn>::SharedPtr client_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto client = std::make_shared<TurnClient>();
  client->send_request();
  rclcpp::shutdown();   // sortie propre après la réponse
  return 0;
}