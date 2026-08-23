#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <numeric>
#include <sstream>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"

class ArmTaskEvaluator : public rclcpp::Node
{
public:
  ArmTaskEvaluator()
  : Node("arm_task_evaluator")
  {
    velocity_penalty_scale_ = declare_parameter<double>("velocity_penalty_scale", 0.01);
    success_reward_ = declare_parameter<double>("success_reward", 5.0);
    proximity_reward_scale_ = declare_parameter<double>("proximity_reward_scale", 0.35);
    gripper_close_reward_scale_ = declare_parameter<double>("gripper_close_reward_scale", 0.25);
    lift_reward_scale_ = declare_parameter<double>("lift_reward_scale", 8.0);
    cube_lift_success_height_ = declare_parameter<double>("cube_lift_success_height", 0.05);
    grasp_success_distance_ = declare_parameter<double>("grasp_success_distance", 0.11);
    grasp_success_closed_ = declare_parameter<double>("grasp_success_closed", 0.75);
    cube_initial_z_ = declare_parameter<double>("cube_initial_z", 1.00);
    max_steps_ = declare_parameter<int>("max_steps", 200);

    reward_publisher_ = create_publisher<std_msgs::msg::Float64>("/arm_task/reward", 10);
    done_publisher_ = create_publisher<std_msgs::msg::Bool>("/arm_task/done", 10);
    success_publisher_ = create_publisher<std_msgs::msg::Bool>("/arm_task/success", 10);
    metrics_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/arm_task/evaluation", 10);

    observation_subscription_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/arm_task/observation", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        evaluate(*msg);
      });

    action_subscription_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "/arm_task/action", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() == 4) {
          ++step_count_;
        }
      });

    reset_service_ = create_service<std_srvs::srv::Trigger>(
      "/arm_task/evaluator_reset",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        reset_episode();
        response->success = true;
        response->message = "arm_task_evaluator episode state reset";
      });

    RCLCPP_INFO(
      get_logger(),
      "Arm task evaluator started. Reward combines task distance, proximity, gripper close, lift, and velocity terms. Success requires grasp-like close or lift.");
  }

private:
  void evaluate(const std_msgs::msg::Float64MultiArray & observation)
  {
    if (observation.data.size() != observation_size_) {
      RCLCPP_WARN(
        get_logger(),
        "Ignoring /arm_task/observation with %zu values. Expected %zu values.",
        observation.data.size(),
        observation_size_);
      return;
    }

    const double task_distance = observation.data[distance_index_];
    const double velocity_norm = compute_velocity_norm(observation.data);
    const double gripper_opening = compute_gripper_opening(observation.data);
    const double gripper_closed = compute_gripper_closed(gripper_opening);
    const double proximity_reward = proximity_reward_scale_ * std::exp(-2.0 * task_distance);
    const double gripper_close_reward =
      gripper_close_reward_scale_ * gripper_closed * std::exp(-4.0 * task_distance);
    const double cube_lift_height = std::max(0.0, observation.data[cube_z_index_] - cube_initial_z_);
    const double lift_reward = lift_reward_scale_ * cube_lift_height;
    const double velocity_penalty = velocity_penalty_scale_ * velocity_norm;

    const bool grasp_success =
      task_distance < grasp_success_distance_ && gripper_closed >= grasp_success_closed_;
    const bool lift_success = cube_lift_height >= cube_lift_success_height_;
    const bool success = lift_success || grasp_success;
    const bool timeout = step_count_ >= max_steps_;
    const bool done = success || timeout;

    double reward = -task_distance + proximity_reward + gripper_close_reward + lift_reward -
      velocity_penalty;
    if (success) {
      reward += success_reward_;
    }

    publish_scalar(reward_publisher_, reward);
    publish_bool(success_publisher_, success);
    publish_bool(done_publisher_, done);
    publish_metrics(
      reward,
      task_distance,
      velocity_norm,
      gripper_opening,
      gripper_closed,
      proximity_reward,
      gripper_close_reward,
      cube_lift_height,
      lift_reward,
      velocity_penalty,
      success,
      done);
  }

  static double compute_velocity_norm(const std::vector<double> & observation)
  {
    double sum_squared_velocity = 0.0;
    for (std::size_t i = 5; i < 10; ++i) {
      sum_squared_velocity += observation[i] * observation[i];
    }
    return std::sqrt(sum_squared_velocity);
  }

  static double compute_gripper_opening(const std::vector<double> & observation)
  {
    return 0.5 * (std::abs(observation[left_finger_index_]) + std::abs(observation[right_finger_index_]));
  }

  static double compute_gripper_closed(double gripper_opening)
  {
    return std::clamp(1.0 - gripper_opening / max_gripper_opening_, 0.0, 1.0);
  }

  void publish_metrics(
    double reward,
    double task_distance,
    double velocity_norm,
    double gripper_opening,
    double gripper_closed,
    double proximity_reward,
    double gripper_close_reward,
    double cube_lift_height,
    double lift_reward,
    double velocity_penalty,
    bool success,
    bool done)
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data = {
      reward,
      task_distance,
      velocity_norm,
      gripper_opening,
      gripper_closed,
      proximity_reward,
      gripper_close_reward,
      cube_lift_height,
      lift_reward,
      velocity_penalty,
      success ? 1.0 : 0.0,
      done ? 1.0 : 0.0,
      static_cast<double>(step_count_)
    };
    metrics_publisher_->publish(msg);
  }

  static void publish_scalar(
    const rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr & publisher,
    double value)
  {
    std_msgs::msg::Float64 msg;
    msg.data = value;
    publisher->publish(msg);
  }

  static void publish_bool(
    const rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr & publisher,
    bool value)
  {
    std_msgs::msg::Bool msg;
    msg.data = value;
    publisher->publish(msg);
  }

  void reset_episode()
  {
    step_count_ = 0;
  }

  static constexpr std::size_t observation_size_ = 20;
  static constexpr std::size_t left_finger_index_ = 3;
  static constexpr std::size_t right_finger_index_ = 4;
  static constexpr std::size_t cube_z_index_ = 15;
  static constexpr std::size_t distance_index_ = 19;
  static constexpr double max_gripper_opening_ = 0.04;
  double velocity_penalty_scale_;
  double success_reward_;
  double proximity_reward_scale_;
  double gripper_close_reward_scale_;
  double lift_reward_scale_;
  double cube_lift_success_height_;
  double grasp_success_distance_;
  double grasp_success_closed_;
  double cube_initial_z_;
  int max_steps_;
  int step_count_ = 0;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr reward_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr done_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr success_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr metrics_publisher_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr observation_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr action_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArmTaskEvaluator>());
  rclcpp::shutdown();
  return 0;
}
