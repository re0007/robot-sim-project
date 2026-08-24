#include <algorithm>
#include <array>
#include <chrono>
#include <memory>
#include <sstream>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;

class ArmTaskController : public rclcpp::Node
{
public:
  ArmTaskController()
  : Node("arm_task_controller"),
    arm_command_(home_arm_command_),
    gripper_command_(home_gripper_command_)
  {
    action_scale_ = declare_parameter<double>("action_scale", 0.035);
    gripper_action_scale_ = declare_parameter<double>("gripper_action_scale", 0.008);

    arm_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/arm_position_controller/commands", 10);
    gripper_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/gripper_position_controller/commands", 10);
    commanded_state_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/arm_task/commanded_state", 10);

    action_subscription_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/arm_task/action", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        handle_action(*msg);
      });

    reset_service_ = create_service<std_srvs::srv::Trigger>(
      "/arm_task/reset",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        reset_to_home();
        response->success = true;
        response->message = "arm_task_controller reset to home command";
      });

    publish_timer_ = create_wall_timer(100ms, [this]() {
      publish_commands();
    });

    publish_commands();

    RCLCPP_INFO(
      get_logger(),
      "Arm task controller started. Publish Float64MultiArray [base_yaw, shoulder, elbow, wrist, gripper] deltas to /arm_task/action; call /arm_task/reset to reset.");
  }

private:
  static double clamp(double value, double lower, double upper)
  {
    return std::max(lower, std::min(value, upper));
  }

  void handle_action(const std_msgs::msg::Float64MultiArray & msg)
  {
    if (msg.data.size() != 5) {
      RCLCPP_WARN(
        get_logger(),
        "Ignoring /arm_task/action with %zu values. Expected 5 values: base_yaw, shoulder, elbow, wrist, gripper.",
        msg.data.size());
      return;
    }

    arm_command_[0] = clamp(
      arm_command_[0] + clamp(msg.data[0], -1.0, 1.0) * action_scale_,
      arm_lower_limits_[0], arm_upper_limits_[0]);
    arm_command_[1] = clamp(
      arm_command_[1] + clamp(msg.data[1], -1.0, 1.0) * action_scale_,
      arm_lower_limits_[1], arm_upper_limits_[1]);
    arm_command_[2] = clamp(
      arm_command_[2] + clamp(msg.data[2], -1.0, 1.0) * action_scale_,
      arm_lower_limits_[2], arm_upper_limits_[2]);
    arm_command_[3] = clamp(
      arm_command_[3] + clamp(msg.data[3], -1.0, 1.0) * action_scale_,
      arm_lower_limits_[3], arm_upper_limits_[3]);
    gripper_command_ = clamp(
      gripper_command_ + clamp(msg.data[4], -1.0, 1.0) * gripper_action_scale_, 0.0, 0.04);

    publish_commands();
  }

  void reset_to_home()
  {
    arm_command_ = home_arm_command_;
    gripper_command_ = home_gripper_command_;
    publish_commands();
  }

  void publish_commands()
  {
    std_msgs::msg::Float64MultiArray arm_msg;
    arm_msg.data = {arm_command_[1], arm_command_[2], arm_command_[3]};
    arm_publisher_->publish(arm_msg);

    std_msgs::msg::Float64MultiArray gripper_msg;
    gripper_msg.data = {gripper_command_, gripper_command_};
    gripper_publisher_->publish(gripper_msg);

    std_msgs::msg::Float64MultiArray state_msg;
    state_msg.data = {
      arm_command_[0],
      arm_command_[1],
      arm_command_[2],
      arm_command_[3],
      gripper_command_};
    commanded_state_publisher_->publish(state_msg);
  }

  std::array<double, 4> arm_command_;
  double gripper_command_;
  double action_scale_;
  double gripper_action_scale_;

  inline static constexpr std::array<double, 4> home_arm_command_ = {0.0, 0.0, 0.0, 0.0};
  inline static constexpr double home_gripper_command_ = 0.04;
  inline static constexpr std::array<double, 4> arm_lower_limits_ = {-1.57, -1.00, -1.30, -1.30};
  inline static constexpr std::array<double, 4> arm_upper_limits_ = {1.57, 1.20, 1.40, 1.40};

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr arm_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gripper_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr commanded_state_publisher_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr action_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArmTaskController>());
  rclcpp::shutdown();
  return 0;
}
