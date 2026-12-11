"""Phase 1: ROS 2 perception node with fault-injection (frame-drop) support.

Subscribes to depth image (when available) or runs a lightweight depth-threshold
detector, and publishes structured perception JSON on /uav/perception.
Supports /uav/fault_inject (Float32 duration_s) to simulate camera frame-drop.
"""

import json
import math
import struct
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float32, String


class PerceptionNode(Node):
    """Publishes obstacle detection & frame-drop flags at 10 Hz."""

    def __init__(self) -> None:
        super().__init__("perception_node")
        self.pub = self.create_publisher(String, "/uav/perception", 10)
        self.fault_sub = self.create_subscription(
            Float32, "/uav/fault_inject", self._fault_cb, 10
        )
        self.depth_sub = self.create_subscription(
            Image, "/camera/depth/image_raw", self._depth_cb, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan, "/scan", self._scan_cb, 10
        )

        self.frame_drop_until: float = 0.0
        self.obstacle_detected: bool = False
        self.obstacle_distance_m: float | None = None
        self.confidence: float = 1.0
        self.obstacle_threshold_m: float = 5.0

        self.timer = self.create_timer(0.1, self._timer_cb)
        self.get_logger().info("PerceptionNode started (publishing /uav/perception)")

    def _fault_cb(self, msg: Float32) -> None:
        duration_s = max(0.0, float(msg.data))
        self.frame_drop_until = time.monotonic() + duration_s
        self.get_logger().warn(f"Injecting camera frame-drop for {duration_s:.2f}s")

    def _scan_cb(self, msg: LaserScan) -> None:
        valid = [r for r in msg.ranges if msg.range_min <= r <= msg.range_max and math.isfinite(r)]
        if not valid:
            self.obstacle_detected = False
            self.obstacle_distance_m = None
            return
        min_d = min(valid)
        self.obstacle_distance_m = round(float(min_d), 3)
        self.obstacle_detected = min_d < self.obstacle_threshold_m
        self.confidence = 0.95

    def _depth_cb(self, msg: Image) -> None:
        if msg.encoding not in ("32FC1", "16UC1") or not msg.data:
            return
        step = 4 if msg.encoding == "32FC1" else 2
        fmt = "<f" if msg.encoding == "32FC1" else "<H"
        scale = 1.0 if msg.encoding == "32FC1" else 0.001
        min_d = float("inf")
        # Sample center band every 8 pixels for bounded-time execution
        for i in range(0, len(msg.data) - step + 1, step * 8):
            val = struct.unpack_from(fmt, msg.data, i)[0] * scale
            if 0.2 < val < min_d and math.isfinite(val):
                min_d = val
        if math.isfinite(min_d):
            self.obstacle_distance_m = round(min_d, 3)
            self.obstacle_detected = min_d < self.obstacle_threshold_m
            self.confidence = 0.90

    def _timer_cb(self) -> None:
        now = time.monotonic()
        frame_drop_active = now < self.frame_drop_until

        payload = {
            "obstacle_detected": False if frame_drop_active else self.obstacle_detected,
            "obstacle_distance_m": None if frame_drop_active else self.obstacle_distance_m,
            "perception_confidence": 0.0 if frame_drop_active else self.confidence,
            "frame_drop_active": frame_drop_active,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
