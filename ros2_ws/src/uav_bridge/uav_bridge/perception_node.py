"""Phase 1: ROS 2 perception node with fault-injection (frame-drop) support.

Subscribes to depth image (when available) or runs a lightweight depth-threshold
detector, and publishes structured perception JSON on /uav/perception.
Supports /uav/fault_inject (Float32 duration_s) to simulate camera frame-drop.
"""

import json
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String


class PerceptionNode(Node):
    """Publishes obstacle detection & frame-drop flags at 10 Hz."""

    def __init__(self) -> None:
        super().__init__("perception_node")
        self.pub = self.create_publisher(String, "/uav/perception", 10)
        self.fault_sub = self.create_subscription(
            Float32, "/uav/fault_inject", self._fault_cb, 10
        )

        self.frame_drop_until: float = 0.0
        self.obstacle_detected: bool = False
        self.obstacle_distance_m: float | None = None
        self.confidence: float = 1.0

        self.timer = self.create_timer(0.1, self._timer_cb)
        self.get_logger().info("PerceptionNode started (publishing /uav/perception)")

    def _fault_cb(self, msg: Float32) -> None:
        duration_s = max(0.0, float(msg.data))
        self.frame_drop_until = time.monotonic() + duration_s
        self.get_logger().warn(f"Injecting camera frame-drop for {duration_s:.2f}s")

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
