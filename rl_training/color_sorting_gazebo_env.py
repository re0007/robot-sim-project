"""Gymnasium-style wrapper for the color sorting task framework."""

from __future__ import annotations

import json
import time
from typing import Any, Dict, Optional, Tuple

import numpy as np
import rclpy
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger

try:
    import gymnasium as gym
    from gymnasium import spaces
except ModuleNotFoundError:
    gym = None
    spaces = None

try:
    from rl_training.arm_gazebo_env import ArmGazeboEnv
except ModuleNotFoundError:
    from arm_gazebo_env import ArmGazeboEnv


BaseEnv = gym.Env if gym is not None else object


class ColorSortingGazeboEnv(BaseEnv):
    """Extend ArmGazeboEnv with color target, basket target, and task stage."""

    metadata = {"render_modes": []}

    def __init__(self, settle_time: float = 0.25, step_timeout: float = 4.0) -> None:
        self.base_env = ArmGazeboEnv(
            settle_time=settle_time,
            step_timeout=step_timeout,
            require_cube_reset=False,
        )
        self.node = self.base_env.node
        self.step_timeout = step_timeout
        self.active_target: Optional[np.ndarray] = None
        self.sorting_state: Dict[str, Any] = {}
        self.prev_completed = 0.0

        self.target_sub = self.node.create_subscription(
            Float64MultiArray,
            "/color_sorting/active_target",
            self._on_active_target,
            10,
        )
        self.state_sub = self.node.create_subscription(
            String,
            "/color_sorting/state",
            self._on_sorting_state,
            10,
        )
        self.scene_reset_client = self.node.create_client(Trigger, "/color_sorting/reset_scene")
        self.sorting_reset_client = self.node.create_client(Trigger, "/color_sorting/reset")

        self.observation_size = 49
        if spaces is not None:
            self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(5,), dtype=np.float32)
            self.observation_space = spaces.Box(
                low=-np.inf, high=np.inf, shape=(self.observation_size,), dtype=np.float32)

    def reset(
        self,
        *,
        seed: Optional[int] = None,
        options: Optional[Dict[str, Any]] = None,
    ) -> Tuple[np.ndarray, Dict[str, Any]]:
        del options
        self.active_target = None
        self.sorting_state = {}
        base_observation, info = self.base_env.reset(seed=seed)
        self._call_optional_trigger(self.scene_reset_client, "/color_sorting/reset_scene")
        self._call_optional_trigger(self.sorting_reset_client, "/color_sorting/reset")
        self._spin_for(0.5)
        base_observation = self.base_env._wait_for_observation()
        self.prev_completed = self._completed_count()
        return self._compose_observation(base_observation), self._make_info(info)

    def step(self, action: np.ndarray) -> Tuple[np.ndarray, float, bool, bool, Dict[str, Any]]:
        base_observation, base_reward, base_done, truncated, info = self.base_env.step(action)
        self._spin_for(0.1)
        completed = self._completed_count()
        stage_reward = 0.05 * self._stage_id()
        completion_reward = 10.0 * max(0.0, completed - self.prev_completed)
        self.prev_completed = completed
        reward = float(base_reward + stage_reward + completion_reward)
        del base_done
        terminated = bool(completed >= 3.0)
        return self._compose_observation(base_observation), reward, terminated, truncated, self._make_info(info)

    def close(self) -> None:
        self.base_env.close()

    def reset_arm_pose(self) -> None:
        """Reset only the robot arm command state, keeping sorting progress intact."""

        self.base_env._call_trigger(self.base_env.task_reset_client, "/arm_task/reset")
        self._spin_for(0.5)

    def _on_active_target(self, msg: Float64MultiArray) -> None:
        if len(msg.data) >= 11:
            self.active_target = np.asarray(msg.data[:11], dtype=np.float32)

    def _on_sorting_state(self, msg: String) -> None:
        try:
            self.sorting_state = json.loads(msg.data)
        except json.JSONDecodeError:
            self.sorting_state = {}

    def _compose_observation(self, base_observation: np.ndarray) -> np.ndarray:
        target = self.active_target
        if target is None:
            target = np.asarray([-1.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], dtype=np.float32)

        color_one_hot = np.zeros(3, dtype=np.float32)
        color_id = int(target[0])
        if 0 <= color_id < 3:
            color_one_hot[color_id] = 1.0

        stage_one_hot = np.zeros(9, dtype=np.float32)
        stage_id = int(target[7])
        if 0 <= stage_id < 9:
            stage_one_hot[stage_id] = 1.0

        ee = base_observation[12:15].astype(np.float32)
        block = target[1:4].astype(np.float32)
        basket = target[4:7].astype(np.float32)
        completed = target[8:11].astype(np.float32)

        return np.concatenate([
            base_observation.astype(np.float32),
            block,
            basket,
            color_one_hot,
            stage_one_hot,
            block - ee,
            basket - block,
            completed,
        ]).astype(np.float32)

    def _completed_count(self) -> float:
        if self.active_target is None:
            return 0.0
        return float(np.sum(self.active_target[8:11]))

    def _stage_id(self) -> float:
        if self.active_target is None:
            return 0.0
        return float(self.active_target[7])

    def _make_info(self, base_info: Dict[str, Any]) -> Dict[str, Any]:
        info = dict(base_info)
        info["color_sorting"] = {
            "active_target": None if self.active_target is None else self.active_target.tolist(),
            "state": self.sorting_state,
            "completed_count": self._completed_count(),
            "stage_id": self._stage_id(),
        }
        return info

    def _call_optional_trigger(self, client: Any, service_name: str) -> None:
        if not client.wait_for_service(timeout_sec=0.5):
            return
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=self.step_timeout)

    def _spin_for(self, duration: float) -> None:
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)


def sample_color_sorting_action() -> np.ndarray:
    return np.random.uniform(low=-1.0, high=1.0, size=(5,)).astype(np.float32)
