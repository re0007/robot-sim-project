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
    success_threshold_ = declare_parameter<double>("success_threshold", 0.08);
    velocity_penalty_scale_ = declare_parameter<double>("velocity_penalty_scale", 0.01);
    success_reward_ = declare_parameter<double>("success_reward", 5.0);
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
      "Arm task evaluator started. Reward target pose: shoulder=0.45, elbow=-0.75, wrist=0.45, left_finger=0.025, right_finger=0.025.");
  }

private:
  void evaluate(const std_msgs::msg::Float64MultiArray & observation)
  {
    if (observation.data.size() != 10) {
      RCLCPP_WARN(
        get_logger(),
        "Ignoring /arm_task/observation with %zu values. Expected 10 values.",
        observation.data.size());
      return;
    }

    const double pose_distance = compute_pose_distance(observation.data);
    const double velocity_norm = compute_velocity_norm(observation.data);

    const bool success = pose_distance < success_threshold_;
    const bool timeout = step_count_ >= max_steps_;
    const bool done = success || timeout;

    double reward = -pose_distance - velocity_penalty_scale_ * velocity_norm;
    if (success) {
      reward += success_reward_;
    }

    publish_scalar(reward_publisher_, reward);
    publish_bool(success_publisher_, success);
    publish_bool(done_publisher_, done);
    publish_metrics(reward, pose_distance, velocity_norm, success, done);
  }

  double compute_pose_distance(const std::vector<double> & observation) const
  {
    double sum_squared_error = 0.0;
    for (std::size_t i = 0; i < target_pose_.size(); ++i) {
      const double error = observation[i] - target_pose_[i];
      sum_squared_error += error * error;
    }
    return std::sqrt(sum_squared_error);
  }

  static double compute_velocity_norm(const std::vector<double> & observation)
  {
    double sum_squared_velocity = 0.0;
    for (std::size_t i = 5; i < 10; ++i) {
      sum_squared_velocity += observation[i] * observation[i];
    }
    return std::sqrt(sum_squared_velocity);
  }

  void publish_metrics(
    double reward,
    double pose_distance,
    double velocity_norm,
    bool success,
    bool done)
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data = {
      reward,
      pose_distance,
      velocity_norm,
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

  const std::array<double, 5> target_pose_ = {0.45, -0.75, 0.45, 0.025, 0.025};
  double success_threshold_;
  double velocity_penalty_scale_;
  double success_reward_;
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
