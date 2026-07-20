#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include <cmath>


struct Position {
    double x = 0.0;
    double y = 0.0;
};

class TopicsQuizNode : public rclcpp::Node
{
public:
    TopicsQuizNode() : Node("topics_quiz_node")
    {
        // --- Waypoints ---
        home_position_.x = 0.0;
        home_position_.y = 0.0;
        pickup_position_.x = -2.342;
        pickup_position_.y = -2.432;

        // --- Subscribers ---
        mission_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/nasa_mission", 10,
            std::bind(&TopicsQuizNode::mission_callback, this, std::placeholders::_1));

        // Odometrie (position actuelle du rover)
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&TopicsQuizNode::odom_callback, this, std::placeholders::_1));

        // Laser (detection d'obstacles)
        auto qos = rclcpp::QoS(10).reliability(rclcpp::ReliabilityPolicy::Reliable);
        laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/laser_scan", qos,
            std::bind(&TopicsQuizNode::laser_callback, this, std::placeholders::_1));

        // --- Publishers ---
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        status_pub_ = this->create_publisher<std_msgs::msg::String>("/mars_rover_status", 10);

        // --- Boucle de controle (10 Hz) ---
        control_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&TopicsQuizNode::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "topics_quiz_node ready. Waiting for NASA commands...");
    }

private:
    // ============ CALLBACKS ============

    // Recoit les commandes de la NASA
    void mission_callback(const std_msgs::msg::String::SharedPtr msg)
    {
        std::string command = msg->data;

        if (command == "Go-Home") {
            if (!is_at_position(home_position_)) {
                RCLCPP_INFO(this->get_logger(), "NASA Command: Go-Home. Returning to base...");
                target_position_ = home_position_;
                has_active_goal_ = true;
                publish_status("moving-to-home");
            } else {
                RCLCPP_INFO(this->get_logger(), "Already at home base.");
            }
        }
        else if (command == "Go-Pickup") {
            if (!is_at_position(pickup_position_)) {
                RCLCPP_INFO(this->get_logger(), "NASA Command: Go-Pickup. Moving to sample site...");
                target_position_ = pickup_position_;
                has_active_goal_ = true;
                publish_status("moving-to-pickup");
            } else {
                RCLCPP_INFO(this->get_logger(), "Already at pickup site.");
            }
        }
        else {
            RCLCPP_WARN(this->get_logger(), "Unknown command: %s", command.c_str());
        }
    }

    // Met a jour la position et l'orientation du rover
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        current_position_.x = msg->pose.pose.position.x;
        current_position_.y = msg->pose.pose.position.y;

        // Extraction du yaw depuis le quaternion (formule directe, sans tf2)
        double qx = msg->pose.pose.orientation.x;
        double qy = msg->pose.pose.orientation.y;
        double qz = msg->pose.pose.orientation.z;
        double qw = msg->pose.pose.orientation.w;
        current_yaw_ = std::atan2(2.0 * (qw * qz + qx * qy),
                                  1.0 - 2.0 * (qy * qy + qz * qz));
    }

    // Detecte les obstacles devant le rover
    void laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        double threshold = 0.8;  // metres
        bool obstacle_left = false;
        bool obstacle_right = false;
        int size = static_cast<int>(msg->ranges.size());

        // Secteur avant-droit : indices 67-100
        for (int i = 67; i <= 100 && i < size; ++i) {
            if (msg->ranges[i] < threshold && msg->ranges[i] > 0.05) {
                obstacle_right = true;
            }
        }
        // Secteur avant-gauche : indices 101-133
        for (int i = 101; i <= 133 && i < size; ++i) {
            if (msg->ranges[i] < threshold && msg->ranges[i] > 0.05) {
                obstacle_left = true;
            }
        }

        front_obstacle_ = obstacle_left || obstacle_right;
        obstacle_on_left_ = obstacle_left;
        obstacle_on_right_ = obstacle_right;
    }

    // ============ BOUCLE DE CONTROLE ============
    void control_loop()
    {
        // Pas de mission active -> on ne fait rien
        if (!has_active_goal_) {
            return;
        }

        double distance = calculate_distance(current_position_, target_position_);

        // Objectif atteint -> on s'arrete
        if (distance < goal_tolerance_) {
            stop_rover();
            has_active_goal_ = false;
            RCLCPP_INFO(this->get_logger(), "Goal reached. Mars rover stopped.");
            publish_status("goal-reached");
            return;
        }

        geometry_msgs::msg::Twist cmd;

        if (front_obstacle_) {
            // Obstacle devant -> on tourne pour l'eviter
            cmd.linear.x = 0.0;
            if (obstacle_on_left_ && !obstacle_on_right_) {
                cmd.angular.z = -0.5;  // tourne a droite
            } else {
                cmd.angular.z = 0.5;   // tourne a gauche
            }
        } else {
            // Pas d'obstacle -> on vise l'objectif
            double angle_to_goal = std::atan2(target_position_.y - current_position_.y,
                                              target_position_.x - current_position_.x);
            double angle_error = normalize_angle(angle_to_goal - current_yaw_);

            if (std::fabs(angle_error) > 0.15) {
                // On pivote sur place pour bien s'orienter d'abord
                cmd.linear.x = 0.0;
                cmd.angular.z = (angle_error > 0) ? 0.4 : -0.4;
            } else {
                // Bien oriente -> on avance avec petite correction
                cmd.linear.x = 0.3;
                cmd.angular.z = 0.5 * angle_error;
            }
        }

        cmd_vel_pub_->publish(cmd);
    }

    // ============ FONCTIONS UTILITAIRES ============

    double calculate_distance(const Position& a, const Position& b)
    {
        return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2));
    }

    double normalize_angle(double angle)
    {
        while (angle > M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }

    bool is_at_position(const Position& target)
    {
        return calculate_distance(current_position_, target) < goal_tolerance_;
    }

    void stop_rover()
    {
        geometry_msgs::msg::Twist cmd;  // tout a zero
        cmd_vel_pub_->publish(cmd);
    }

    void publish_status(const std::string& status)
    {
        auto msg = std_msgs::msg::String();
        msg.data = status;
        status_pub_->publish(msg);
    }

    // ============ ATTRIBUTS ============
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    Position current_position_;
    Position target_position_;
    Position home_position_;
    Position pickup_position_;
    double current_yaw_ = 0.0;
    bool has_active_goal_ = false;
    bool front_obstacle_ = false;
    bool obstacle_on_left_ = false;
    bool obstacle_on_right_ = false;
    double goal_tolerance_ = 0.1;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TopicsQuizNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}