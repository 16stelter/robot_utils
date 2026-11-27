import os
from typing import Any
import struct

from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from rclpy.serialization import serialize_message, deserialize_message
from rosidl_runtime_py.utilities import get_message

from udp_bridge.udp_transport import UdpTransport
from udp_bridge.common import MsgType

class BridgeClient:
    def __init__(self, node: Node, udp_transport: UdpTransport, params: dict[str, Any]):
        self.node = node
        self.udp_transport = udp_transport
        self.hostname = self.udp_transport.hostname

        self._qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=params.get("queue_max_size", 5),
        )

        self._publishers: dict[str, Any] = {}

    def handle_message(self, msg_type: MsgType, msg_id: int, sender_hostname: str, payload: bytes, source: tuple[str, int]):
        if msg_type == MsgType.ADVERTISE:
            pass
        elif msg_type == MsgType.TOPIC:
            if len(payload) < 4:
                return
            name_len, type_len = struct.unpack("!HH", payload[:4])
            header_end = 4 + name_len + type_len
            if len(payload) < header_end:
                return
            name = payload[4 : 4 + name_len].decode("utf-8")
            topic_type = payload[4 + name_len : header_end].decode("utf-8")
            raw_msg = payload[header_end:]

            if name.startswith(f"/{self.hostname}/") or name.startswith(f"{self.hostname}/"):
                name = name[len(self.hostname) + 1 :]
            elif name.startswith("/"):
                name = f"/{sender_hostname}{name}"
            else:
                name = f"/{sender_hostname}/{name}"

            if name not in self._publishers:
                try:
                    msg_cls = get_message(topic_type)
                except Exception as e:
                    self.node.get_logger().error(f"Could not get message class for type {topic_type} with error {e}")
                    return
                self._publishers[name] = self.node.create_publisher(msg_cls, name, qos_profile=self._qos)
                self.node.get_logger().info(f"Created publisher for topic {name} with type {topic_type}")
            pub = self._publishers[name]
            if pub is not None:
                pub.publish(raw_msg)
        elif msg_type == MsgType.SRV_RESP:
            pass
        elif msg_type == MsgType.ACT_GOAL_RESP:
            pass
        elif msg_type == MsgType.ACT_FEEDBACK:
            pass
        elif msg_type == MsgType.ACT_RESULT:
            pass
        elif msg_type == MsgType.ACK:
            pass
