import os
import time
from typing import Any
from collections import deque
import struct

from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

from udp_bridge.udp_transport import UdpTransport
from udp_bridge.common import MsgType

class BridgeServer:
    def __init__(self, node: Node, udp_transport: UdpTransport, params: dict[str, Any]):
        self.node = node
        self.udp_transport = udp_transport

        queue_size = params.get("sender_queue_max_size", 5)
        send_frequency = params.get("send_frequency", 10)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=queue_size,
        )

        self._subscriptions = []
        self._topics: list[tuple[deque[bytes], list[str]]] = []
        self._service_clients = []
        self._action_clients = []

        for topic in params.get("topics", []):
            name = topic["name"]
            topic_type = topic["type"]
            target_ips = topic.get("target_ips", [])

            msg_cls = get_message(topic_type)
            name_bytes = name.encode("utf-8")
            type_bytes = topic_type.encode("utf-8")
            header = (
                bytes([MsgType.TOPIC])
                + struct.pack("!HH", len(name_bytes), len(type_bytes))
                + name_bytes
                + type_bytes
            )
            queue: deque[bytes] = deque(maxlen=queue_size)

            sub = self.node.create_subscription(
                msg_cls,
                name,
                lambda msg, q=queue, h=header: self._message_callback(msg, q, h),
                qos,
                raw=True,
            )
            self._subscriptions.append(sub)
            self._topics.append((queue, target_ips))

        self._send_timer = self.node.create_timer(1.0 / send_frequency, self.send_tick)

    def _message_callback(self, data, queue, header):
        queue.append(header + data)


    def send_tick(self):
        for queue, target_ips in self._topics:
            if queue and target_ips:
                self.udp_transport.send(queue.popleft(), target_ips)


    def handle_message(self, msg_type: MsgType, msg_id: int, sender_hostname: str, payload: bytes, source: tuple[str, int]):
        if msg_type == MsgType.TOPIC:
            pass
        elif msg_type == MsgType.SRV_REQ:
            pass
        elif msg_type == MsgType.ACT_GOAL:
            pass
        elif msg_type == MsgType.ACT_CANCEL:
            pass
        elif msg_type == MsgType.ACK:
            pass