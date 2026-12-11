"""Phase 0: Minimal PX4 offboard control node with hardcoded NED waypoints.

Streams continuous offboard_control_mode + trajectory_setpoint messages
at 10 Hz, arms the vehicle, and flies a square pattern at 5m AGL (z = -5.0 NED).
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
)


WAYPOINTS_NED = [
    (0.0, 0.0, -5.0),
    (10.0, 0.0, -5.0),
    (10.0, 10.0, -5.0),
    (0.0, 10.0, -5.0),
    (0.0, 0.0, -5.0),
]


class OffboardControlNode(Node):
    """Streams offboard setpoints and executes a hardcoded NED waypoint loop."""

    def __init__(self) -> None:
        super().__init__("offboard_control")

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.offboard_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", qos
        )
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", qos
        )
        self.cmd_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", qos
        )
        self.pos_sub = self.create_subscription(
            VehicleLocalPosition, "/fmu/out/vehicle_local_position", self._pos_cb, qos
        )

        self.current_pos = (0.0, 0.0, 0.0)
        self.wp_idx = 0
        self.tick_count = 0
        self.timer = self.create_timer(0.1, self._timer_cb)

    def _pos_cb(self, msg: VehicleLocalPosition) -> None:
        self.current_pos = (msg.x, msg.y, msg.z)

    def _timer_cb(self) -> None:
        self._publish_offboard_control_mode()

        if self.tick_count == 10:
            self._set_offboard_mode()
            self._arm()

        target = WAYPOINTS_NED[self.wp_idx]
        self._publish_trajectory_setpoint(*target)

        dist_sq = sum((a - b) ** 2 for a, b in zip(self.current_pos, target))
        if dist_sq < 1.0 and self.tick_count > 20:
            if self.wp_idx < len(WAYPOINTS_NED) - 1:
                self.wp_idx += 1
                self.get_logger().info(f"Advancing to waypoint {self.wp_idx}: {WAYPOINTS_NED[self.wp_idx]}")
            else:
                self.get_logger().info("Mission complete, commanding LAND")
                self._land()
                self.timer.cancel()

        self.tick_count += 1

    def _publish_offboard_control_mode(self) -> None:
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_pub.publish(msg)

    def _publish_trajectory_setpoint(self, x: float, y: float, z: float) -> None:
        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.yaw = 0.0
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.setpoint_pub.publish(msg)

    def _send_vehicle_command(self, command: int, param1: float = 0.0, param2: float = 0.0) -> None:
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.cmd_pub.publish(msg)

    def _arm(self) -> None:
        self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info("Arm command sent")

    def _set_offboard_mode(self) -> None:
        self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.get_logger().info("Offboard mode command sent")

    def _land(self) -> None:
        self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OffboardControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
