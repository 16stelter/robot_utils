import os
import time
from typing import Any
from collections import deque
import struct
import threading

from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message, get_service
from rclpy.serialization import serialize_message, deserialize_message

from udp_bridge.udp_transport import UdpTransport
from udp_bridge.common import MsgType

class BridgeServer:
    def __init__(self, node: Node, udp_transport: UdpTransport, params: dict[str, Any]):
        self.node = node
        self.udp_transport = udp_transport

        queue_size = params.get("sender_queue_max_size", 5)
        send_frequency = params.get("send_frequency", 10)
        advertise_frequency = params.get("advertise_frequency", 1)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=queue_size,
        )

        self._subscriptions = []
        self._topics: list[tuple[deque[bytes], list[str]]] = []
        self._service_clients: dict[str, tuple[Any, Any]] = {}
        self._service_ads: dict[str, tuple[bytes, set[str]]] = {}
        self._pending_ads: dict[int, str] = {}
        self._advertise_lock = threading.Lock()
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

        for service in params.get("services", []):
            name = service["name"]
            service_type = service["type"]
            target_ips = service.get("target_ips", [])

            srv_cls = get_service(service_type)
            client = self.node.create_client(srv_cls, name)
            self._service_clients[name] = (client, srv_cls)

            if target_ips:
                name_bytes = name.encode("utf-8")
                type_bytes = service_type.encode("utf-8")
                header = (
                    bytes([MsgType.ADVERTISE, MsgType.SRV_REQ])
                    + struct.pack("!HH", len(name_bytes), len(type_bytes))
                    + name_bytes
                    + type_bytes
                )
                self._service_ads[name] = (header, set(target_ips))

        self._send_timer = self.node.create_timer(1.0 / send_frequency, self.send_tick)
        if self._service_ads:
            self._advertise_timer = self.node.create_timer(1.0 / advertise_frequency, self.advertise_tick)

    def _message_callback(self, data, queue, header):
        queue.append(header + data)

    def send_tick(self):
        for queue, target_ips in self._topics:
            if queue and target_ips:
                self.udp_transport.send(queue.popleft(), target_ips)

    def advertise_tick(self):
        with self._advertise_lock:
            if not self._service_ads:
                self._advertise_timer.cancel()
                return
            ads_to_send = [
                (name, header, list(target_ips))
                for name, (header, target_ips) in self._service_ads.items()
            ]
        for name, header, targets in ads_to_send:
            msg_id = self.udp_transport.send(header, targets)
            if any(not ip.endswith(".255") for ip in targets):
                with self._advertise_lock:
                    if name in self._service_ads:
                        self._pending_ads[msg_id] = name


    def handle_message(self, msg_type: MsgType, msg_id: int, sender_hostname: str, payload: bytes, source: tuple[str, int]):
        if msg_type == MsgType.TOPIC:
            pass # Not implemented yet
        elif msg_type == MsgType.SRV_REQ:
            self.handle_service_request(msg_id, payload, source)
        elif msg_type == MsgType.ACT_GOAL:
            pass
        elif msg_type == MsgType.ACT_CANCEL:
            pass
        elif msg_type == MsgType.ACK:
            self.handle_ack(msg_id, source)

    def handle_service_request(self, msg_id: int, payload: bytes, source: tuple[str, int]):
        if len(payload) < 2:
            return
        (name_len,) = struct.unpack_from("!H", payload[:2])
        header_end = 2 + name_len
        if len(payload) < header_end:
            return
        name = payload[2:header_end].decode("utf-8")
        raw_req = payload[header_end:]

        if name not in self._service_clients:
            self.node.get_logger().error(f"Received request for unknown service {name}")
            return

        client, srv_cls = self._service_clients[name]
        if not client.service_is_ready():
            self.node.get_logger().warning(f"Service {name} is not available")
            return
        try:
            req = deserialize_message(raw_req, srv_cls.Request)
        except Exception as e:
            self.node.get_logger().error(f"Could not deserialize request for service {name} with error {e}")
            return

        def on_response(future):
            try:
                response = future.result()
            except Exception as e:
                self.node.get_logger().error(f"Service call for {name} failed with error {e}")
                return
            raw_resp = serialize_message(response)
            self.udp_transport.send(bytes([MsgType.SRV_RESP]) + raw_resp, source, msg_id=msg_id)

        future = client.call_async(req)
        future.add_done_callback(on_response)

    def handle_ack(self, msg_id: int, source: tuple[str, int]):
        with self._advertise_lock:
            name = self._pending_ads.pop(msg_id, None)
            if name not in self._service_ads:
                return
            _, target_ips = self._service_ads[name]
            target_ips.discard(source[0])
            if  all(ip.endswith(".255") for ip in target_ips):
                for mid in [k for k, v in self._pending_ads.items() if v == name]:
                    del self._pending_ads[mid]
            if not target_ips:
                del self._service_ads[name]
                self.node.get_logger().info(f"All clients acknowledged advertisement for {name}")
                if not self._service_ads:
                    self._advertise_timer.cancel()
                    self.node.get_logger().info("All advertisements acknowledged.")