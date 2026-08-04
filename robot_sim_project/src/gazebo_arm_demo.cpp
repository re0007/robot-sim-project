#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

using namespace std::chrono_literals;

class GazeboArmDemo : public rclcpp::Node
{
public:
  GazeboArmDemo() : Node("gazebo_arm_demo")
  {
    arm_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/arm_position_controller/commands", 10);

    gripper_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/gripper_position_controller/commands", 10);

    timer_ = create_wall_timer(100ms, [this]() {
      const double t = now().seconds();

      std_msgs::msg::Float64MultiArray arm_msg;
      arm_msg.data = {
        0.04 * std::sin(t),
        -0.20 + 0.08 * std::sin(t * 0.8),
        0.15 + 0.06 * std::sin(t * 1.2)
      };

      const double gripper_opening = 0.02 + 0.015 * std::sin(t * 1.5);

      std_msgs::msg::Float64MultiArray gripper_msg;
      gripper_msg.data = {
        gripper_opening,
        gripper_opening
      };

      arm_publisher_->publish(arm_msg);
      gripper_publisher_->publish(gripper_msg);
    });

    RCLCPP_INFO(get_logger(), "Gazebo arm and gripper demo publisher started");
  }

private:
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr arm_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gripper_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GazeboArmDemo>());
  rclcpp::shutdown();
  return 0;
}