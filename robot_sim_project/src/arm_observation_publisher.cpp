#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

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

    target_cube_pose_subscription_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/color_sorting/red_cube_pose", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        update_target_cube_pose(*msg);
      });
    commanded_state_subscription_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/arm_task/commanded_state", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        update_commanded_state(*msg);
      });
    RCLCPP_INFO(
      get_logger(),
      "Arm observation publisher started. /arm_task/observation is 22D: joint positions, joint velocities, end-effector xyz, cube xyz, ee-to-cube xyz, distance.");
  }

private:
  struct Point3
  {
    double x;
    double y;
    double z;
  };

  void publish_observation(const sensor_msgs::msg::JointState & joint_state)
  {
    std::unordered_map<std::string, std::size_t> joint_index;
    for (std::size_t i = 0; i < joint_state.name.size(); ++i) {
      joint_index[joint_state.name[i]] = i;
    }

    std_msgs::msg::Float64MultiArray observation;
    observation.data.reserve(22);

    observation.data.push_back(base_yaw_position_);
    for (const auto & joint_name : joint_names_) {
      observation.data.push_back(read_value(joint_state.position, joint_index, joint_name));
    }

    observation.data.push_back(0.0);
    for (const auto & joint_name : joint_names_) {
      observation.data.push_back(read_value(joint_state.velocity, joint_index, joint_name));
    }

    const Point3 end_effector_position = estimate_end_effector_position(observation.data);
    const Point3 vector_to_cube = {
      target_cube_position_.x - end_effector_position.x,
      target_cube_position_.y - end_effector_position.y,
      target_cube_position_.z - end_effector_position.z
    };
    const double distance_to_cube = std::sqrt(
      vector_to_cube.x * vector_to_cube.x +
      vector_to_cube.y * vector_to_cube.y +
      vector_to_cube.z * vector_to_cube.z);

    observation.data.push_back(end_effector_position.x);
    observation.data.push_back(end_effector_position.y);
    observation.data.push_back(end_effector_position.z);
    observation.data.push_back(target_cube_position_.x);
    observation.data.push_back(target_cube_position_.y);
    observation.data.push_back(target_cube_position_.z);
    observation.data.push_back(vector_to_cube.x);
    observation.data.push_back(vector_to_cube.y);
    observation.data.push_back(vector_to_cube.z);
    observation.data.push_back(distance_to_cube);

    observation_publisher_->publish(observation);
  }

  static Point3 estimate_end_effector_position(const std::vector<double> & observation)
  {
    const double shoulder = observation[1];
    const double elbow = observation[2];
    const double wrist = observation[3];
    const double base_yaw = observation[0];

    const double theta1 = shoulder;
    const double theta2 = shoulder + elbow;
    const double theta3 = shoulder + elbow + wrist;

    const double planar_reach =
      link1_length_ * std::sin(theta1) +
        link2_length_ * std::sin(theta2) +
        link3_length_ * std::sin(theta3) +
        gripper_tip_length_ * std::sin(theta3);

    Point3 position{
      planar_reach * std::cos(base_yaw),
      planar_reach * std::sin(base_yaw),
      shoulder_height_ +
        link1_length_ * std::cos(theta1) +
        link2_length_ * std::cos(theta2) +
        link3_length_ * std::cos(theta3) +
        gripper_tip_length_ * std::cos(theta3)
    };

    return position;
  }

  void update_target_cube_pose(const std_msgs::msg::Float64MultiArray & msg)
  {
    if (msg.data.size() < 3) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        5000,
        "Ignoring /color_sorting/red_cube_pose with %zu values. Expected at least 3.",
        msg.data.size());
      return;
    }

    target_cube_position_ = {msg.data[0], msg.data[1], msg.data[2]};
    has_live_cube_pose_ = true;
  }

  void update_commanded_state(const std_msgs::msg::Float64MultiArray & msg)
  {
    if (msg.data.size() < 1) {
      return;
    }
    base_yaw_position_ = msg.data[0];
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

  static constexpr double shoulder_height_ = 0.14;
  static constexpr double link1_length_ = 0.8;
  static constexpr double link2_length_ = 0.7;
  static constexpr double link3_length_ = 0.45;
  static constexpr double gripper_tip_length_ = 0.25;
  bool has_live_cube_pose_ = false;
  double base_yaw_position_ = 0.0;
  Point3 target_cube_position_ = {0.62, 0.0, 1.00};

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr observation_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr target_cube_pose_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr commanded_state_subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArmObservationPublisher>());
  rclcpp::shutdown();
  return 0;
}
