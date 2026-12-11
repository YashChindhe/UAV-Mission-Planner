"""Phase 1: ROS 2 <-> Python WebSocket Bridge.

Aggregates PX4 odometry, battery, and /uav/perception into WorldState JSON,
streams it to connected WebSocket clients on ws://0.0.0.0:8765, and translates
incoming MissionCommand JSON into PX4 offboard_control_mode + trajectory_setpoint.
"""

import asyncio
import json
import math
import os
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from px4_msgs.msg import (
    BatteryStatus,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleGlobalPosition,
    VehicleLocalPosition,
    VehicleStatus,
)
from std_msgs.msg import Float32, String
import websockets


class WorldStateBridgeNode(Node):
    """Bridges ROS 2 PX4/perception topics to a WebSocket JSON server."""

    def __init__(self) -> None:
        super().__init__("world_state_bridge")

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
        self.fault_pub = self.create_publisher(Float32, "/uav/fault_inject", 10)

        self.create_subscription(
            VehicleLocalPosition, "/fmu/out/vehicle_local_position", self._pos_cb, qos
        )
        self.create_subscription(
            BatteryStatus, "/fmu/out/battery_status", self._bat_cb, qos
        )
        self.create_subscription(
            String, "/uav/perception", self._perc_cb, 10
        )
        self.create_subscription(
            VehicleStatus, "/fmu/out/vehicle_status", self._status_cb, qos
        )
        self.create_subscription(
            VehicleCommandAck, "/fmu/out/vehicle_command_ack", self._ack_cb, qos
        )
        self.create_subscription(
            VehicleGlobalPosition, "/fmu/out/vehicle_global_position", self._gps_cb, qos
        )

        self._state_lock = threading.Lock()
        self.state = {
            "timestamp_ms": 0,
            "position_ned": [0.0, 0.0, 0.0],
            "velocity_ned": [0.0, 0.0, 0.0],
            "wind_ned": [0.0, 0.0, 0.0],
            "battery_pct": 100.0,
            "heartbeat_age_ms": 0,
            "ekf_healthy": True,
            "gnss_spoof_detected": False,
            "obstacle_detected": False,
            "obstacle_distance_m": None,
            "perception_confidence": 1.0,
            "frame_drop_active": False,
            "current_mode": "TAKEOFF",
        }
        self._last_rx_ms = int(time.monotonic() * 1000)
        self._last_cmd_ms = int(time.monotonic() * 1000)
        self._target_ned = [0.0, 0.0, -5.0]
        self._target_yaw = 0.0
        self._armed = False

        self.create_timer(0.1, self._control_tick)

    def _pos_cb(self, msg: VehicleLocalPosition) -> None:
        with self._state_lock:
            self._last_rx_ms = int(time.monotonic() * 1000)
            self.state["position_ned"] = [float(msg.x), float(msg.y), float(msg.z)]
            self.state["velocity_ned"] = [float(msg.vx), float(msg.vy), float(msg.vz)]
            self.state["ekf_healthy"] = bool(getattr(msg, "xy_valid", True) and getattr(msg, "z_valid", True))

    def _bat_cb(self, msg: BatteryStatus) -> None:
        with self._state_lock:
            self.state["battery_pct"] = max(0.0, min(100.0, float(msg.remaining) * 100.0))

    def _status_cb(self, msg: VehicleStatus) -> None:
        with self._state_lock:
            # arming_state == 2 means ARMED in PX4 VehicleStatus
            self._armed = (getattr(msg, "arming_state", 0) == 2)

    def _ack_cb(self, msg: VehicleCommandAck) -> None:
        if getattr(msg, "result", 0) != 0:
            self.get_logger().warn(
                f"PX4 VehicleCommand {msg.command} rejected/failed with result={msg.result}"
            )

    def _gps_cb(self, msg: VehicleGlobalPosition) -> None:
        with self._state_lock:
            lat, lon, alt = float(msg.lat), float(msg.lon), float(msg.alt)
            self.state["gps_position_wgs84"] = [lat, lon, alt]
            if not getattr(msg, "lat_lon_valid", True):
                self.state["gnss_spoof_detected"] = True
                return
            if not hasattr(self, "_gps_origin"):
                self._gps_origin = (lat, lon, alt)
            else:
                o_lat, o_lon, _ = self._gps_origin
                d_n = math.radians(lat - o_lat) * 6378137.0
                d_e = math.radians(lon - o_lon) * 6378137.0 * math.cos(math.radians(o_lat))
                ekf_n, ekf_e, _ = self.state["position_ned"]
                if math.hypot(d_n - ekf_n, d_e - ekf_e) > 15.0:
                    self.state["gnss_spoof_detected"] = True

    def _perc_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            with self._state_lock:
                self.state.update(data)
        except json.JSONDecodeError:
            pass

    def get_world_state_json(self) -> str:
        now_ms = int(time.monotonic() * 1000)
        with self._state_lock:
            self.state["timestamp_ms"] = now_ms
            self.state["heartbeat_age_ms"] = max(0, now_ms - self._last_rx_ms)
            return json.dumps(self.state)

    def apply_command(self, raw: str) -> None:
        try:
            data = json.loads(raw)
        except json.JSONDecodeError:
            return

        if "inject_frame_drop_s" in data:
            msg = Float32()
            msg.data = float(data["inject_frame_drop_s"])
            self.fault_pub.publish(msg)
            return

        if "setpoint_ned" in data:
            self._last_cmd_ms = int(time.monotonic() * 1000)
            self._target_ned = [float(v) for v in data["setpoint_ned"]]
        if "yaw_rad" in data:
            self._target_yaw = float(data["yaw_rad"])
        if "mode" in data:
            self.state["current_mode"] = str(data["mode"])
            if data["mode"] == "LAND":
                self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            elif not self._armed:
                self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self._armed = True

    def _control_tick(self) -> None:
        now_ms = int(time.monotonic() * 1000)
        if self._armed and (now_ms - self._last_cmd_ms) > 500:
            # Autonomous watchdog: hold current position if Python agent loop stalls > 500 ms
            self._target_ned = list(self.state["position_ned"])
            self.state["current_mode"] = "AVOID_OR_HOLD"

        now_us = int(self.get_clock().now().nanoseconds / 1000)
        ocm = OffboardControlMode()
        ocm.position = True
        ocm.timestamp = now_us
        self.offboard_pub.publish(ocm)

        sp = TrajectorySetpoint()
        sp.position = self._target_ned
        sp.yaw = self._target_yaw
        sp.timestamp = now_us
        self.setpoint_pub.publish(sp)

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


async def _ws_handler(websocket, node: WorldStateBridgeNode) -> None:
    expected_token = os.getenv("BRIDGE_WS_TOKEN", "").strip()
    if expected_token:
        auth = websocket.request_headers.get("Authorization", "")
        if auth != f"Bearer {expected_token}":
            await websocket.close(code=1008, reason="Unauthorized")
            return

    async def sender():
        while True:
            await websocket.send(node.get_world_state_json())
            await asyncio.sleep(0.1)

    async def receiver():
        async for message in websocket:
            node.apply_command(message)

    await asyncio.gather(sender(), receiver())


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WorldStateBridgeNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    async def serve():
        async with websockets.serve(lambda ws: _ws_handler(ws, node), "0.0.0.0", 8765):
            node.get_logger().info("WorldState WebSocket bridge listening on ws://0.0.0.0:8765")
            await asyncio.Future()

    try:
        asyncio.run(serve())
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
