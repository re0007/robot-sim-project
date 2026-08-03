#include <chrono>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class CmdVelPublisher : public rclcpp::Node
{
public:
  CmdVelPublisher() : Node("cmd_vel_publisher")
  {
    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    timer_ = this->create_wall_timer(
      500ms,
      std::bind(&CmdVelPublisher::publish_cmd_vel, this));

    RCLCPP_INFO(this->get_logger(), "cmd_vel_publisher started");
  }

private:
  void publish_cmd_vel()
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = 0.2;
    msg.angular.z = 0.3;

    publisher_->publish(msg);

    RCLCPP_INFO(
      this->get_logger(),
      "Publishing cmd_vel: linear.x=%.2f angular.z=%.2f",
      msg.linear.x,
      msg.angular.z);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelPublisher>());
  rclcpp::shutdown();
  return 0;
}
