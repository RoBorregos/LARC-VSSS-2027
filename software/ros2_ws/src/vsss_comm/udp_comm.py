#!/usr/bin/env python3
"""UDP/Wi-Fi communication manager and ROS 2 node for the three VSSS robots."""

import socket
import struct

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

# CHECK: Make sure the package/module name matches your folder inside software/ros2_ws/src
# (for example, vsss_comm -> from vsss_comm.constants import ...).
from vsss_comm.constants import (
    DEFAULT_PORT,
    LOCAL_LISTEN_PORT,
    ROBOT_ENDPOINTS,
    ROBOT_IDS,
    SOCKET_BUFFER_SIZE,
    SOCKET_TIMEOUT_S,
    STATE_PACKET_SIZE,
)


class MultiRobotUDPClient:
    """Manages a non-blocking UDP socket to send/receive data for 3 robots."""

    def __init__(self, endpoints: dict, local_port: int = LOCAL_LISTEN_PORT):
        self.endpoints = endpoints
        self.local_port = local_port
        self.sock = None
        self._connect()

    def _connect(self) -> None:
        """Create and bind the UDP socket."""
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.bind(("", self.local_port))
            self.sock.settimeout(SOCKET_TIMEOUT_S)
            self.sock.setblocking(False)
        except socket.error as exc:
            print(f"[UDP] Socket setup error: {exc}")
            self.sock = None

    def pack_robot_command(self, robot_id: int, twist_msg: Twist) -> bytes:
        """Pack command data for one robot into bytes.

        CHANGE WHEN CONFIRMED: Update the struct format and fields once Dorian /
        the ESP32-S3 firmware confirms the exact byte layout expected over Wi-Fi.
        Right now this is only a placeholder packing robot_id + Twist x, y, angular.z.
        """
        return struct.pack(
            "<Bfff",
            robot_id,
            float(twist_msg.linear.x),
            float(twist_msg.linear.y),
            float(twist_msg.angular.z),
        )

    def send_command(self, robot_id: int, twist_msg: Twist) -> bool:
        """Send a UDP packet to a specific robot (0, 1, or 2)."""
        if self.sock is None or robot_id not in self.endpoints:
            return False

        target = self.endpoints[robot_id]
        payload = self.pack_robot_command(robot_id, twist_msg)
        try:
            self.sock.sendto(payload, (target["ip"], target["port"]))
            return True
        except socket.error as exc:
            print(f"[UDP] Send error to robot {robot_id}: {exc}")
            return False

    def poll_telemetry(self) -> list[tuple[tuple[str, int], bytes]]:
        """Read all currently available incoming UDP packets without blocking."""
        if self.sock is None:
            return []

        packets = []
        while True:
            try:
                data, addr = self.sock.recvfrom(SOCKET_BUFFER_SIZE)
                packets.append((addr, data))
            except BlockingIOError:
                break
            except socket.error as exc:
                print(f"[UDP] Receive error: {exc}")
                break
        return packets

    def close(self) -> None:
        """Close the UDP socket cleanly."""
        if self.sock is not None:
            self.sock.close()
            self.sock = None


class VSSSUDPNode(Node):
    """ROS 2 node handling Wi-Fi/UDP communication for the three robots."""

    def __init__(self):
        super().__init__("vsss_udp_node")

        # CHANGE WHEN CONFIRMED: Confirm exact ROS 2 topic names and message types
        # with Carlos / Dorian. Twist is used for robot velocity.
        for robot_id in ROBOT_IDS:
            topic_name = f"/robot_{robot_id}/cmd_vel"
            self.create_subscription(
                Twist,
                topic_name,
                lambda msg, rid=robot_id: self._cmd_callback(rid, msg),
                10,
            )
            self.get_logger().info(f"Subscribed to {topic_name}")

        self.udp_client = MultiRobotUDPClient(ROBOT_ENDPOINTS, DEFAULT_PORT)
        self.create_timer(0.02, self._rx_timer_callback)

    def _cmd_callback(self, robot_id: int, msg: Twist) -> None:
        """Forward incoming ROS 2 Twist command to the target robot over UDP."""
        self.udp_client.send_command(robot_id, msg)

    def _rx_timer_callback(self) -> None:
        """Poll incoming UDP packets and parse/publish telemetry when defined.

        CHANGE WHEN CONFIRMED: Update packet unpacking and ROS 2 publishing once
        the incoming telemetry format and topic are confirmed.
        """
        packets = self.udp_client.poll_telemetry()
        for addr, data in packets:
            if len(data) == STATE_PACKET_SIZE:
                self.get_logger().debug(f"Received {len(data)} bytes from {addr}")

    def destroy_node(self) -> None:
        self.udp_client.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VSSSUDPNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()