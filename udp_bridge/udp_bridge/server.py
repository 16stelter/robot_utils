import os
import time
from typing import Any
from collections import deque
import struct
import threading

from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy
from rclpy.action import ActionClient
from rosidl_runtime_py.utilities import get_message, get_service, get_action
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
        self._latched_topics: list[tuple[deque[bytes], list[str]]] = []
        self._service_clients: dict[str, tuple[Any, Any]] = {}
        self._action_clients: dict[str, tuple[Any, Any]] = {}
        self._active_goals: dict[tuple[str, int], Any] = {}
        self._goal_lock = threading.Lock()
        self._ads: dict[tuple[str, str], tuple[bytes, set[str]]] = {}
        self._pending_ads: dict[int, tuple[str, str]] = {}
        self._advertise_lock = threading.Lock()

        for topic in params.get("topics", []):
            name = topic["name"]
            topic_type = topic["type"]
            target_ips = topic.get("target_ips", [])
            transient_local = topic.get("transient_local", False)

            msg_cls = get_message(topic_type)
            name_bytes = name.encode("utf-8")
            type_bytes = topic_type.encode("utf-8")
            header = (
                bytes([MsgType.TOPIC])
                + struct.pack("!BHH", int(transient_local), len(name_bytes), len(type_bytes))
                + name_bytes
                + type_bytes
            )
            queue: deque[bytes] = deque(maxlen=queue_size)
            latched_cache: deque[bytes] | None = deque(maxlen=queue_size) if transient_local else None
            topic_qos = qos
            if transient_local:
                topic_qos = QoSProfile(
                    reliability=ReliabilityPolicy.RELIABLE,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=queue_size,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                )

            sub = self.node.create_subscription(
                msg_cls,
                name,
                lambda msg, q=queue, h=header, lc=latched_cache: self._message_callback(msg, q, h, lc),
                topic_qos,
                raw=True,
            )
            self._subscriptions.append(sub)
            self._topics.append((queue, target_ips))
            if latched_cache is not None:
                self._latched_topics.append((latched_cache, target_ips))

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
                self._ads[("srv", name)] = (header, set(target_ips))

        for action in params.get("actions", []):
            name = action["name"]
            action_type = action["type"]
            target_ips = action.get("target_ips", [])

            act_cls = get_action(action_type)
            client = ActionClient(self.node, act_cls, name)
            self._action_clients[name] = (client, act_cls)

            if target_ips:
                name_bytes = name.encode("utf-8")
                type_bytes = action_type.encode("utf-8")
                header = (
                    bytes([MsgType.ADVERTISE, MsgType.ACT_GOAL])
                    + struct.pack("!HH", len(name_bytes), len(type_bytes))
                    + name_bytes
                    + type_bytes
                )
                self._ads[("act", name)] = (header, set(target_ips))

        self._send_timer = self.node.create_timer(1.0 / send_frequency, self.send_tick)
        if self._ads or self._latched_topics:
            self._advertise_timer = self.node.create_timer(1.0 / advertise_frequency, self.advertise_tick)

    def _message_callback(self, data, queue, header, latched_cache=None):
        packet = header + data
        queue.append(packet)
        if latched_cache is not None:
            latched_cache.append(packet)

    def send_tick(self):
        for queue, target_ips in self._topics:
            if queue and target_ips:
                self.udp_transport.send(queue.popleft(), target_ips)

    def advertise_tick(self):
        for latched_cache, target_ips in self._latched_topics:
            if target_ips:
                for packet in list(latched_cache):
                    self.udp_transport.send(packet, target_ips)
        with self._advertise_lock:
            if not self._ads and not self._latched_topics:
                self._advertise_timer.cancel()
                return
            ads_to_send = [
                (ad_key, header, list(target_ips))
                for ad_key, (header, target_ips) in self._ads.items()
            ]
        for ad_key, header, targets in ads_to_send:
            msg_id = self.udp_transport.send(header, targets)
            if any(not ip.endswith(".255") for ip in targets):
                with self._advertise_lock:
                    if ad_key in self._ads:
                        self._pending_ads[msg_id] = ad_key


    def handle_message(self, msg_type: MsgType, msg_id: int, sender_hostname: str, payload: bytes, source: tuple[str, int]):
        if msg_type == MsgType.SRV_REQ:
            self.handle_service_request(msg_id, payload, source)
        elif msg_type == MsgType.ACT_GOAL:
            self.handle_action_goal(msg_id, payload, source)
        elif msg_type == MsgType.ACT_CANCEL:
            self.handle_action_cancel(msg_id, payload, source)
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

    def handle_action_goal(self, msg_id: int, payload: bytes, source: tuple[str, int]):
        if len(payload) < 2:
            return
        (name_len,) = struct.unpack_from("!H", payload[:2])
        header_end = 2 + name_len
        if len(payload) < header_end:
            return
        name = payload[2:header_end].decode("utf-8")
        raw_goal = payload[header_end:]

        if name not in self._action_clients:
            self.node.get_logger().error(f"Received goal for unknown action {name}")
            return

        client, act_cls = self._action_clients[name]
        if not client.server_is_ready():
            self.node.get_logger().warning(f"Action server for {name} is not available")
            self.udp_transport.send(bytes([MsgType.ACT_GOAL_RESP, 0]), source, msg_id=msg_id)
            return

        try:
            goal_msg = deserialize_message(raw_goal, act_cls.Goal)
        except Exception as e:
            self.node.get_logger().error(f"Could not deserialize goal for action {name} with error {e}")
            self.udp_transport.send(bytes([MsgType.ACT_GOAL_RESP, 0]), source, msg_id=msg_id)
            return

        goal_key = (source[0], msg_id)
        with self._goal_lock:
            self._active_goals[goal_key] = None

        def on_feedback(feedback_msg):
            raw_feedback = serialize_message(feedback_msg.feedback)
            self.udp_transport.send(bytes([MsgType.ACT_FEEDBACK]) + raw_feedback, source, msg_id=msg_id)

        def on_result(future):
            with self._goal_lock:
                self._active_goals.pop(goal_key, None)
            try:
                result = future.result()
            except Exception as e:
                self.node.get_logger().error(f"Action goal for {name} failed with error {e}")
                return
            raw_result = serialize_message(result.result)
            self.udp_transport.send(bytes([MsgType.ACT_RESULT]) + struct.pack("!b", result.status) + raw_result, source, msg_id=msg_id)

        def on_goal_response(future):
            try:
                goal_handle = future.result()
            except Exception as e:
                with self._goal_lock:
                    self._active_goals.pop(goal_key, None)
                self.node.get_logger().error(f"Action goal for {name} failed with error {e}")
                self.udp_transport.send(bytes([MsgType.ACT_GOAL_RESP, 0]), source, msg_id=msg_id)
                return
            self.udp_transport.send(bytes([MsgType.ACT_GOAL_RESP, int(goal_handle.accepted)]), source, msg_id=msg_id)
            if not goal_handle.accepted:
                with self._goal_lock:
                    self._active_goals.pop(goal_key, None)
                return
            with self._goal_lock:
                prev = self._active_goals.get(goal_key)
                self._active_goals[goal_key] = goal_handle
            if prev == "CANCEL":
                goal_handle.cancel_goal_async()
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(on_result)

        send_goal_future = client.send_goal_async(goal_msg, feedback_callback=on_feedback)
        send_goal_future.add_done_callback(on_goal_response)

    def handle_action_cancel(self, msg_id: int, payload: bytes, source: tuple[str, int]):
        goal_key = (source[0], msg_id)
        with self._goal_lock:
            if goal_key not in self._active_goals:
                self.node.get_logger().warning(f"Received cancel request for unknown goal from {source}")
                return
            goal_handle = self._active_goals.get(goal_key)
            if goal_handle is None:
                self._active_goals[goal_key] = "CANCEL"
                return
        if goal_handle != "CANCEL":
            goal_handle.cancel_goal_async()    

    def handle_ack(self, msg_id: int, source: tuple[str, int]):
        with self._advertise_lock:
            name = self._pending_ads.pop(msg_id, None)
            if name not in self._ads:
                return
            _, target_ips = self._ads[name]
            target_ips.discard(source[0])
            if  all(ip.endswith(".255") for ip in target_ips):
                for mid in [k for k, v in self._pending_ads.items() if v == name]:
                    del self._pending_ads[mid]
            if not target_ips:
                del self._ads[name]
                self.node.get_logger().info(f"All clients acknowledged advertisement for {name[1]}")
                if not self._ads and not self._latched_topics:
                    self._advertise_timer.cancel()
                    self.node.get_logger().info("All advertisements acknowledged.")
