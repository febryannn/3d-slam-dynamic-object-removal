#!/usr/bin/env python3
import asyncio
import json
import math
import threading
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String


def epoch_to_stamp(epoch_s: float):
    sec = int(epoch_s)
    nanosec = int(round((epoch_s - sec) * 1_000_000_000))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    stamp = Time(seconds=0).to_msg()
    stamp.sec = sec
    stamp.nanosec = nanosec
    return stamp


def yaw_to_quaternion(yaw: float):
    half = 0.5 * yaw
    return 0.0, 0.0, math.sin(half), math.cos(half)


class YoloWsBridgeNode(Node):
    def __init__(self):
        super().__init__("yolo_ws_bridge_node")

        self.declare_parameter("listen_ip", "0.0.0.0")
        self.declare_parameter("listen_port", 8766)
        self.declare_parameter("odom_topic", "/yolo/odom")
        self.declare_parameter("json_topic", "/yolo/marker_json")
        self.declare_parameter("frame_id", "yolo_start")
        self.declare_parameter("child_frame_id", "yolo_base_link")
        self.declare_parameter("stamp_source", "yolo_capture_time")
        self.declare_parameter("max_clock_skew_warn_s", 0.05)

        self.listen_ip = self.get_parameter("listen_ip").value
        self.listen_port = int(self.get_parameter("listen_port").value)
        self.frame_id = self.get_parameter("frame_id").value
        self.child_frame_id = self.get_parameter("child_frame_id").value
        self.stamp_source = self.get_parameter("stamp_source").value
        self.max_clock_skew_warn_s = float(self.get_parameter("max_clock_skew_warn_s").value)

        odom_topic = self.get_parameter("odom_topic").value
        json_topic = self.get_parameter("json_topic").value
        self.odom_pub = self.create_publisher(Odometry, odom_topic, 50)
        self.json_pub = self.create_publisher(String, json_topic, 50)

        self.loop = asyncio.new_event_loop()
        self.server = None
        self.server_thread = threading.Thread(target=self._run_server_loop, daemon=True)
        self.server_thread.start()

        self.get_logger().info(
            f"YOLO WebSocket bridge listening on ws://{self.listen_ip}:{self.listen_port}/yolo, "
            f"publishing {odom_topic} and {json_topic}, stamp_source={self.stamp_source}"
        )

    def destroy_node(self):
        if self.loop.is_running():
            self.loop.call_soon_threadsafe(self.loop.stop)
        self.server_thread.join(timeout=2.0)
        super().destroy_node()

    def _run_server_loop(self):
        asyncio.set_event_loop(self.loop)
        try:
            import websockets
        except ImportError:
            self.get_logger().error("Python package 'websockets' belum terinstal.")
            return

        async def start_server():
            self.server = await websockets.serve(
                self._handle_client, self.listen_ip, self.listen_port)

        self.loop.run_until_complete(start_server())
        self.loop.run_forever()

        if self.server is not None:
            self.server.close()
            self.loop.run_until_complete(self.server.wait_closed())
        self.loop.close()

    async def _handle_client(self, websocket, path=None):
        del path
        client = getattr(websocket, "remote_address", "unknown")
        self.get_logger().info(f"YOLO WebSocket client connected: {client}")
        try:
            async for message in websocket:
                self._handle_message(message)
        except Exception as exc:
            self.get_logger().warn(f"YOLO WebSocket client disconnected: {exc}")

    def _handle_message(self, message: str):
        receive_ros_time_epoch_s = time.time()
        try:
            payload = json.loads(message)
        except json.JSONDecodeError as exc:
            self.get_logger().warn(f"Payload YOLO bukan JSON valid: {exc}")
            return

        if not payload.get("detected", 0):
            return

        payload["receive_ros_time_epoch_s"] = receive_ros_time_epoch_s
        stamp = self._select_stamp(payload, receive_ros_time_epoch_s)

        try:
            x = float(payload["x_rel_m"])
            y = float(payload["y_rel_m"])
            yaw = float(payload["yaw_rel_rad"])
        except (KeyError, TypeError, ValueError) as exc:
            self.get_logger().warn(f"Payload YOLO kurang field pose relatif: {exc}")
            return

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.frame_id
        odom.child_frame_id = self.child_frame_id
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        raw = String()
        raw.data = json.dumps(payload, separators=(",", ":"), sort_keys=True)

        self.odom_pub.publish(odom)
        self.json_pub.publish(raw)

    def _select_stamp(self, payload: dict, receive_ros_time_epoch_s: float):
        if self.stamp_source == "receive_time":
            return self.get_clock().now().to_msg()

        if self.stamp_source != "yolo_capture_time":
            self.get_logger().warn(
                f"stamp_source '{self.stamp_source}' tidak dikenal; fallback receive_time"
            )
            return self.get_clock().now().to_msg()

        try:
            capture_epoch_s = float(payload["capture_wall_time_epoch_s"])
            if not math.isfinite(capture_epoch_s) or capture_epoch_s <= 0.0:
                raise ValueError("capture_wall_time_epoch_s invalid")
        except (KeyError, TypeError, ValueError) as exc:
            self.get_logger().warn(
                f"Timestamp capture YOLO tidak valid; fallback receive_time: {exc}")
            return self.get_clock().now().to_msg()

        skew_s = receive_ros_time_epoch_s - capture_epoch_s
        if abs(skew_s) > self.max_clock_skew_warn_s:
            self.get_logger().warn(
                f"Clock/latency YOLO besar: receive-capture={skew_s:.3f}s "
                f"(threshold={self.max_clock_skew_warn_s:.3f}s)"
            )
        return epoch_to_stamp(capture_epoch_s)


def main():
    rclpy.init()
    node = YoloWsBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
