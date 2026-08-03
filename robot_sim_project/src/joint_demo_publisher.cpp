#include <cmath>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

using namespace std::chrono_literals;

class JointDemoPublisher : public rclcpp::Node
{
public:
  JointDemoPublisher() : Node("joint_demo_publisher")
  {
    publisher_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    start_time_ = this->now();

    timer_ = this->create_wall_timer(
      50ms,
      std::bind(&JointDemoPublisher::publish_joint_states, this));

    RCLCPP_INFO(this->get_logger(), "joint_demo_publisher started");
  }

private:
  void publish_joint_states()
  {
    const double t = (this->now() - start_time_).seconds();

    sensor_msgs::msg::JointState msg;
    msg.header.stamp = this->now();

    msg.name = {
      "joint1",
      "joint2",
      "joint3",
      "left_gripper_joint",
      "right_gripper_joint"
    };

    msg.position = {
      0.8 * std::sin(t),
      0.7 * std::sin(t * 0.7),
      0.6 * std::sin(t * 1.2),
      0.3 + 0.25 * std::sin(t * 1.5),
      -0.3 - 0.25 * std::sin(t * 1.5)
    };

    publisher_->publish(msg);
  }

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time start_time_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<JointDemoPublisher>());
  rclcpp::shutdown();
  return 0;
}