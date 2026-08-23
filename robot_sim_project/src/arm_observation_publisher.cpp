#include <algorithm>
#include <array>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

class ArmObservationPublisher : public rclcpp::Node
{
public:
  ArmObservationPublisher()
  : Node("arm_observation_publisher")
  {
    observation_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/arm_task/observation", 10);

    joint_state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        publish_observation(*msg);
      });

    RCLCPP_INFO(
      get_logger(),
      "Arm observation publisher started. /arm_task/observation order: shoulder_pos, elbow_pos, wrist_pos, left_finger_pos, right_finger_pos, shoulder_vel, elbow_vel, wrist_vel, left_finger_vel, right_finger_vel.");
  }

private:
  void publish_observation(const sensor_msgs::msg::JointState & joint_state)
  {
    std::unordered_map<std::string, std::size_t> joint_index;
    for (std::size_t i = 0; i < joint_state.name.size(); ++i) {
      joint_index[joint_state.name[i]] = i;
    }

    std_msgs::msg::Float64MultiArray observation;
    observation.data.reserve(joint_names_.size() * 2);

    for (const auto & joint_name : joint_names_) {
      observation.data.push_back(read_value(joint_state.position, joint_index, joint_name));
    }

    for (const auto & joint_name : joint_names_) {
      observation.data.push_back(read_value(joint_state.velocity, joint_index, joint_name));
    }

    observation_publisher_->publish(observation);
  }

  static double read_value(
    const std::vector<double> & values,
    const std::unordered_map<std::string, std::size_t> & joint_index,
    const std::string & joint_name)
  {
    const auto it = joint_index.find(joint_name);
    if (it == joint_index.end() || it->second >= values.size()) {
      return std::numeric_limits<double>::quiet_NaN();
    }

    return values[it->second];
  }

  const std::array<std::string, 5> joint_names_ = {
    "shoulder_joint",
    "elbow_joint",
    "wrist_joint",
    "left_finger_joint",
    "right_finger_joint"
  };

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr observation_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArmObservationPublisher>());
  rclcpp::shutdown();
  return 0;
}
