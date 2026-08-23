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
#include "tf2_msgs/msg/tf_message.hpp"

class ArmObservationPublisher : public rclcpp::Node
{
public:
  ArmObservationPublisher()
  : Node("arm_observation_publisher")
  {
    target_cube_pose_index_ = declare_parameter<int>("target_cube_pose_index", 2);

    observation_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/arm_task/observation", 10);

    joint_state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        publish_observation(*msg);
      });

    world_pose_subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/world/pick_place_world/pose/info", 10,
      [this](const tf2_msgs::msg::TFMessage::SharedPtr msg) {
        update_target_cube_pose(*msg);
      });

    RCLCPP_INFO(
      get_logger(),
      "Arm observation publisher started. /arm_task/observation is 20D: joint positions, joint velocities, end-effector xyz, cube xyz, ee-to-cube xyz, distance.");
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
    observation.data.reserve(20);

    for (const auto & joint_name : joint_names_) {
      observation.data.push_back(read_value(joint_state.position, joint_index, joint_name));
    }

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
    const double shoulder = observation[0];
    const double elbow = observation[1];
    const double wrist = observation[2];

    const double theta1 = shoulder;
    const double theta2 = shoulder + elbow;
    const double theta3 = shoulder + elbow + wrist;

    Point3 position{
      link1_length_ * std::sin(theta1) +
        link2_length_ * std::sin(theta2) +
        link3_length_ * std::sin(theta3) +
        gripper_tip_length_ * std::sin(theta3),
      0.0,
      shoulder_height_ +
        link1_length_ * std::cos(theta1) +
        link2_length_ * std::cos(theta2) +
        link3_length_ * std::cos(theta3) +
        gripper_tip_length_ * std::cos(theta3)
    };

    return position;
  }

  void update_target_cube_pose(const tf2_msgs::msg::TFMessage & msg)
  {
    if (target_cube_pose_index_ < 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        5000,
        "target_cube_pose_index is negative. Keeping fallback cube pose.");
      return;
    }

    const auto index = static_cast<std::size_t>(target_cube_pose_index_);
    if (index >= msg.transforms.size()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        5000,
        "Pose bridge message has %zu transforms, but target_cube_pose_index is %zu. Keeping fallback cube pose.",
        msg.transforms.size(),
        index);
      return;
    }

    const auto & translation = msg.transforms[index].transform.translation;
    target_cube_position_ = {translation.x, translation.y, translation.z};
    has_live_cube_pose_ = true;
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
  int target_cube_pose_index_;
  bool has_live_cube_pose_ = false;
  Point3 target_cube_position_ = {0.65, 0.0, 0.90};

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr observation_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr world_pose_subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArmObservationPublisher>());
  rclcpp::shutdown();
  return 0;
}
