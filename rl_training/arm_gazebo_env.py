"""Minimal ROS 2 / Gazebo arm environment for future Gymnasium training.

This module intentionally keeps the first environment wrapper small:
it bridges Python RL code to the ROS 2 task interfaces that already exist:

- /arm_task/action
- /arm_task/reset
- /arm_task/reset_cube
- /arm_task/evaluator_reset
- /arm_task/observation
- /arm_task/reward
- /arm_task/done
- /arm_task/evaluation

If gymnasium is installed, ArmGazeboEnv subclasses gymnasium.Env and exposes
Box action / observation spaces. If gymnasium is not installed, the same
reset() and step() methods still work for random-policy smoke tests.
"""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, Float64MultiArray
from std_srvs.srv import Trigger

try:
    import gymnasium as gym
    from gymnasium import spaces
except ModuleNotFoundError:  # Keep the smoke test usable before installing RL deps.
    gym = None
    spaces = None


@dataclass
class StepData:
    observation: Optional[np.ndarray] = None
    reward: Optional[float] = None
    done: Optional[bool] = None
    evaluation: Optional[np.ndarray] = None


BaseEnv = gym.Env if gym is not None else object


class ArmGazeboEnv(BaseEnv):
    """Small action / observation / reward / done wrapper around ROS 2 topics."""

    metadata = {"render_modes": []}

    def __init__(
        self,
        step_timeout: float = 4.0,
        settle_time: float = 0.2,
        require_cube_reset: bool = False,
    ) -> None:
        if not rclpy.ok():
            rclpy.init()

        self.node: Node = rclpy.create_node("arm_gazebo_env")
        self.step_timeout = step_timeout
        self.settle_time = settle_time
        self.require_cube_reset = require_cube_reset
        self.observation_size = 22
        self._data = StepData()

        self.action_pub = self.node.create_publisher(
            Float64MultiArray, "/arm_task/action", 10)
        self.observation_sub = self.node.create_subscription(
            Float64MultiArray, "/arm_task/observation", self._on_observation, 10)
        self.reward_sub = self.node.create_subscription(
            Float64, "/arm_task/reward", self._on_reward, 10)
        self.done_sub = self.node.create_subscription(
            Bool, "/arm_task/done", self._on_done, 10)
        self.evaluation_sub = self.node.create_subscription(
            Float64MultiArray, "/arm_task/evaluation", self._on_evaluation, 10)

        self.task_reset_client = self.node.create_client(Trigger, "/arm_task/reset")
        self.cube_reset_client = self.node.create_client(Trigger, "/arm_task/reset_cube")
        self.evaluator_reset_client = self.node.create_client(
            Trigger, "/arm_task/evaluator_reset")

        if spaces is not None:
            self.action_space = spaces.Box(
                low=-1.0, high=1.0, shape=(5,), dtype=np.float32)
            self.observation_space = spaces.Box(
                low=-np.inf, high=np.inf, shape=(self.observation_size,), dtype=np.float32)

    def reset(
        self,
        *,
        seed: Optional[int] = None,
        options: Optional[Dict[str, Any]] = None,
    ) -> Tuple[np.ndarray, Dict[str, Any]]:
        if gym is not None:
            super().reset(seed=seed)

        del options
        if seed is not None:
            np.random.seed(seed)

        self._data = StepData()
        if self.require_cube_reset:
            self._call_optional_trigger(
                self.cube_reset_client,
                "/arm_task/reset_cube",
                required=True,
            )
        self._call_trigger(self.task_reset_client, "/arm_task/reset")
        self._call_trigger(self.evaluator_reset_client, "/arm_task/evaluator_reset")
        self._spin_for(self.settle_time)

        observation = self._wait_for_observation()
        return observation, self._make_info()

    def step(self, action: np.ndarray) -> Tuple[np.ndarray, float, bool, bool, Dict[str, Any]]:
        action = np.asarray(action, dtype=np.float64).reshape(-1)
        if action.shape != (5,):
            raise ValueError(f"Expected action shape (5,), got {action.shape}")

        clipped_action = np.clip(action, -1.0, 1.0)
        self._data.reward = None
        self._data.done = None
        self._data.evaluation = None

        msg = Float64MultiArray()
        msg.data = clipped_action.tolist()
        self.action_pub.publish(msg)

        self._spin_for(self.settle_time)
        observation = self._wait_for_observation()
        reward = self._wait_for_reward()
        done = self._wait_for_done()

        terminated = bool(done)
        truncated = False
        return observation, reward, terminated, truncated, self._make_info()

    def close(self) -> None:
        if getattr(self, "node", None) is not None:
            self.node.destroy_node()
            self.node = None

    def _on_observation(self, msg: Float64MultiArray) -> None:
        self._data.observation = np.asarray(msg.data, dtype=np.float32)

    def _on_reward(self, msg: Float64) -> None:
        self._data.reward = float(msg.data)

    def _on_done(self, msg: Bool) -> None:
        self._data.done = bool(msg.data)

    def _on_evaluation(self, msg: Float64MultiArray) -> None:
        self._data.evaluation = np.asarray(msg.data, dtype=np.float32)

    def _call_trigger(self, client: Any, service_name: str) -> None:
        if not client.wait_for_service(timeout_sec=self.step_timeout):
            raise RuntimeError(f"Service not available: {service_name}")

        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=self.step_timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError(f"Service call failed: {service_name}")
        if not bool(future.result().success):
            raise RuntimeError(
                f"Service call returned failure: {service_name}: {future.result().message}")

    def _call_optional_trigger(
        self,
        client: Any,
        service_name: str,
        *,
        required: bool,
    ) -> None:
        wait_timeout = self.step_timeout if required else 0.5
        if not client.wait_for_service(timeout_sec=wait_timeout):
            if required:
                raise RuntimeError(f"Service not available: {service_name}")
            self.node.get_logger().warning(
                f"Optional service not available, skipping: {service_name}")
            return

        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=self.step_timeout)
        if not future.done() or future.result() is None:
            if required:
                raise RuntimeError(f"Service call failed: {service_name}")
            self.node.get_logger().warning(f"Optional service call failed: {service_name}")
            return
        if not bool(future.result().success):
            message = future.result().message
            if required:
                raise RuntimeError(f"Service call returned failure: {service_name}: {message}")
            self.node.get_logger().warning(
                f"Optional service returned failure: {service_name}: {message}")

    def _wait_for_observation(self) -> np.ndarray:
        start = time.monotonic()
        while time.monotonic() - start < self.step_timeout:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if (
                self._data.observation is not None
                and self._data.observation.shape == (self.observation_size,)
            ):
                return self._data.observation.copy()
        raise TimeoutError("Timed out waiting for /arm_task/observation")

    def _wait_for_reward(self) -> float:
        start = time.monotonic()
        while time.monotonic() - start < self.step_timeout:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self._data.reward is not None and math.isfinite(self._data.reward):
                return float(self._data.reward)
        raise TimeoutError("Timed out waiting for /arm_task/reward")

    def _wait_for_done(self) -> bool:
        start = time.monotonic()
        while time.monotonic() - start < self.step_timeout:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self._data.done is not None:
                return bool(self._data.done)
        raise TimeoutError("Timed out waiting for /arm_task/done")

    def _spin_for(self, duration: float) -> None:
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def _make_info(self) -> Dict[str, Any]:
        info: Dict[str, Any] = {}
        if self._data.evaluation is not None:
            values = self._data.evaluation.tolist()
            keys = [
                "reward",
                "task_distance",
                "velocity_norm",
                "gripper_opening",
                "gripper_closed",
                "proximity_reward",
                "gripper_close_reward",
                "cube_lift_height",
                "lift_reward",
                "velocity_penalty",
                "success",
                "done",
                "step_count",
            ]
            info["evaluation"] = dict(zip(keys, values))
        return info


def sample_random_action() -> np.ndarray:
    return np.random.uniform(low=-1.0, high=1.0, size=(5,)).astype(np.float32)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--steps", type=int, default=10)
    parser.add_argument("--seed", type=int, default=7)
    args = parser.parse_args()

    env = ArmGazeboEnv()
    try:
        observation, info = env.reset(seed=args.seed)
        print(f"reset observation={np.round(observation, 4).tolist()} info={info}")

        for step in range(args.steps):
            action = sample_random_action()
            observation, reward, terminated, truncated, info = env.step(action)
            print(
                "step={step} action={action} reward={reward:.4f} "
                "terminated={terminated} truncated={truncated} "
                "observation={observation} info={info}".format(
                    step=step,
                    action=np.round(action, 3).tolist(),
                    reward=reward,
                    terminated=terminated,
                    truncated=truncated,
                    observation=np.round(observation, 4).tolist(),
                    info=info,
                )
            )
            if terminated or truncated:
                break
    finally:
        env.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
