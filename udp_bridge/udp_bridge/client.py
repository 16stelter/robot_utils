import os
from typing import Any
import struct
import threading

from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from rclpy.serialization import serialize_message, deserialize_message
from rosidl_runtime_py.utilities import get_message, get_service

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
        self._service_servers: dict[str, Any] = {}
        self._service_timeout: float = params.get("service_timeout", 5.0)
        self._pending_requests: dict[int, tuple[threading.Event, list[bytes | None]]] = {}
        self._pending_lock = threading.Lock()

    def handle_message(self, msg_type: MsgType, msg_id: int, sender_hostname: str, payload: bytes, source: tuple[str, int]):
        if msg_type == MsgType.ADVERTISE:
            self.handle_advertise(sender_hostname, msg_id, payload, source)
        elif msg_type == MsgType.TOPIC:
            self.handle_topic(sender_hostname, payload)
        elif msg_type == MsgType.SRV_RESP:
            self.handle_service_response(msg_id, payload)
        elif msg_type == MsgType.ACT_GOAL_RESP:
            pass
        elif msg_type == MsgType.ACT_FEEDBACK:
            pass
        elif msg_type == MsgType.ACT_RESULT:
            pass
        elif msg_type == MsgType.ACK:
            pass

    def handle_advertise(self, sender_hostname: str, msg_id: int, payload: bytes, source: tuple[str, int]):
        if sender_hostname == self.hostname:
            return
        self.udp_transport.send(bytes([MsgType.ACK]), source, msg_id)
        if len(payload) < 5:
            return
        try:
            ad_type = MsgType(payload[0])
        except ValueError:
            self.node.get_logger().warning(f"Unknown advertisement type {payload[0]} received from {source}")
            return
        name_len, type_len = struct.unpack_from("!HH", payload, 1)
        header_end = 5 + name_len + type_len
        if len(payload) < header_end:
            return
        remote_name = payload[5 : 5 + name_len].decode("utf-8")
        interface_type = payload[5 + name_len : header_end].decode("utf-8")

        if ad_type == MsgType.SRV_REQ:
            if remote_name.startswith(f"/{self.hostname}/") or remote_name.startswith(f"{self.hostname}/"):
                local_name = remote_name[len(self.hostname) + 1 :]
            elif remote_name.startswith("/"):
                local_name = f"/{sender_hostname}{remote_name}"
            else:
                local_name = f"/{sender_hostname}/{remote_name}"

            if local_name in self._service_servers:
                return

            try:
                srv_cls = get_service(interface_type)
            except Exception as e:
                self.node.get_logger().error(f"Could not get service class for type {interface_type} with error {e}")
                return

            remote_name_bytes = remote_name.encode("utf-8")
            header = bytes([MsgType.SRV_REQ]) + struct.pack("!H", len(remote_name_bytes)) + remote_name_bytes

            def service_callback(request, response):
                raw_req = serialize_message(request)
                event = threading.Event()
                result_container: list[bytes | None] = [None]
                with self._pending_lock:
                    req_id = self.udp_transport.send(header + raw_req, source)
                    self._pending_requests[req_id] = (event, result_container)
                if not event.wait(timeout=self._service_timeout):
                    with self._pending_lock:
                        self._pending_requests.pop(req_id, None)
                    self.node.get_logger().warning(f"Service call for {local_name} timed out")
                    return response
                raw_resp = result_container[0]
                if raw_resp is None:
                    return response
                try:
                    return deserialize_message(raw_resp, srv_cls.Response)
                except Exception as e:
                    self.node.get_logger().error(f"Could not deserialize response for service {local_name} with error {e}")
                    return response

            self._service_servers[local_name] = self.node.create_service(srv_cls, local_name, service_callback)
            self.node.get_logger().info(f"Created service server for {local_name} with type {interface_type}")

        
    def handle_topic(self, sender_hostname: str, payload: bytes):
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

    def handle_service_response(self, msg_id: int, payload: bytes):
        with self._pending_lock:
            pending = self._pending_requests.pop(msg_id, None)
        if pending is None:
            return
        event, result_container = pending
        result_container[0] = payload
        event.set()