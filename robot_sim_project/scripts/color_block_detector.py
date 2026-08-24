#!/usr/bin/env python3
"""Detect red / blue / green blocks from the Gazebo top-down RGB camera."""

from __future__ import annotations

import json
from typing import Dict, List, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray, String


COLOR_IDS = {"red": 0.0, "blue": 1.0, "green": 2.0}


class ColorBlockDetector(Node):
    def __init__(self) -> None:
        super().__init__("color_block_detector")
        self.image_topic = self.declare_parameter("image_topic", "/sorting_camera/image").value
        self.table_min_x = float(self.declare_parameter("table_min_x", 0.45).value)
        self.table_max_x = float(self.declare_parameter("table_max_x", 1.25).value)
        self.table_min_y = float(self.declare_parameter("table_min_y", -0.30).value)
        self.table_max_y = float(self.declare_parameter("table_max_y", 0.30).value)
        self.block_z = float(self.declare_parameter("block_z", 1.00).value)
        self.min_area = float(self.declare_parameter("min_area", 80.0).value)

        self.bridge = CvBridge()
        self.detections_pub = self.create_publisher(
            Float64MultiArray, "/color_sorting/detections", 10)
        self.json_pub = self.create_publisher(String, "/color_sorting/detections_json", 10)
        self.image_sub = self.create_subscription(
            Image, self.image_topic, self._on_image, 10)
        self.get_logger().info(
            f"Color detector ready: {self.image_topic} -> /color_sorting/detections_json")

    def _on_image(self, msg: Image) -> None:
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warning(f"Failed to convert image: {exc}")
            return

        detections = self._detect(image)
        flat = Float64MultiArray()
        for detection in detections:
            flat.data.extend([
                COLOR_IDS[detection["color"]],
                detection["confidence"],
                detection["pixel_x"],
                detection["pixel_y"],
                detection["world_x"],
                detection["world_y"],
                detection["world_z"],
                detection["bbox_x"],
                detection["bbox_y"],
                detection["bbox_w"],
                detection["bbox_h"],
            ])
        self.detections_pub.publish(flat)

        text = String()
        text.data = json.dumps({"detections": detections}, sort_keys=True)
        self.json_pub.publish(text)

    def _detect(self, image: np.ndarray) -> List[Dict[str, float]]:
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        masks = {
            "red": cv2.bitwise_or(
                cv2.inRange(hsv, np.array([0, 80, 60]), np.array([12, 255, 255])),
                cv2.inRange(hsv, np.array([168, 80, 60]), np.array([180, 255, 255])),
            ),
            "blue": cv2.inRange(hsv, np.array([95, 70, 50]), np.array([130, 255, 255])),
            "green": cv2.inRange(hsv, np.array([40, 60, 40]), np.array([85, 255, 255])),
        }

        detections: List[Dict[str, float]] = []
        for color, mask in masks.items():
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue
            contour = max(contours, key=cv2.contourArea)
            area = float(cv2.contourArea(contour))
            if area < self.min_area:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            cx = x + 0.5 * w
            cy = y + 0.5 * h
            world_x, world_y = self._pixel_to_table(cx, cy, image.shape[1], image.shape[0])
            detections.append({
                "color": color,
                "confidence": min(1.0, area / 2500.0),
                "pixel_x": float(cx),
                "pixel_y": float(cy),
                "world_x": world_x,
                "world_y": world_y,
                "world_z": self.block_z,
                "bbox_x": float(x),
                "bbox_y": float(y),
                "bbox_w": float(w),
                "bbox_h": float(h),
            })
        return detections

    def _pixel_to_table(
        self,
        px: float,
        py: float,
        width: int,
        height: int,
    ) -> Tuple[float, float]:
        world_x = self.table_min_x + (py / max(1, height - 1)) * (self.table_max_x - self.table_min_x)
        world_y = self.table_min_y + (px / max(1, width - 1)) * (self.table_max_y - self.table_min_y)
        return float(world_x), float(world_y)


def main() -> None:
    rclpy.init()
    node = ColorBlockDetector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
