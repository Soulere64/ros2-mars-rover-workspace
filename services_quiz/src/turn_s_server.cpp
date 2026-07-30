#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <services_quiz_srv/srv/turn.hpp>
#include <chrono>
#include <memory>

using namespace std::chrono_literals;
using Turn = services_quiz_srv::srv::Turn;

class TurnServer : public rclcpp::Node {
public:
  TurnServer() : Node("turn_server") {
    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    service_ = this->create_service<Turn>(
        "/turn",
        std::bind(&TurnServer::handle_turn, this,
                  std::placeholders::_1, std::placeholders::_2));
    RCLCPP_INFO(this->get_logger(), "Turn service ready.");
  }

private:
  void handle_turn(const std::shared_ptr<Turn::Request> request,
                   std::shared_ptr<Turn::Response> response) {
    auto twist = geometry_msgs::msg::Twist();

    // Sens de rotation : gauche = positif, droite = négatif
    double direction_sign = (request->direction == "right") ? -1.0 : 1.0;
    twist.angular.z = direction_sign * request->angular_velocity;

    RCLCPP_INFO(this->get_logger(), "Turning %s at %.2f rad/s for %.2f s",
                request->direction.c_str(), request->angular_velocity, request->time);

    // Tourne pendant la durée demandée
    auto start = this->now();
    rclcpp::Rate rate(20);  // 20 Hz
    while ((this->now() - start).seconds() < request->time) {
      publisher_->publish(twist);
      rate.sleep();
    }

    // Stop
    twist.angular.z = 0.0;
    publisher_->publish(twist);

    response->success = true;
    RCLCPP_INFO(this->get_logger(), "Turn completed.");
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Service<Turn>::SharedPtr service_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TurnServer>());
  rclcpp::shutdown();
  return 0;
}