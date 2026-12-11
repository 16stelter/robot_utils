import os
from typing import Any
import struct
import threading
from collections import deque

from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from action_msgs.msg import GoalStatus
from rclpy.serialization import serialize_message, deserialize_message
from rosidl_runtime_py.utilities import get_message, get_service, get_action
from rclpy.task import Future


from udp_bridge.udp_transport import UdpTransport
from udp_bridge.common import MsgType

class BridgeClient:
    def __init__(self, node: Node, udp_transport: UdpTransport, params: dict[str, Any]):
        self.node = node
        self.udp_transport = udp_transport
        self.hostname = self.udp_transport.hostname

        # We do not preserve original QoS settings.
        # By forcing RELIABLE, we ensure that all subscribers can use the bridge.
        self._qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=params.get("queue_max_size", 5),
        )
        self._latched_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=params.get("queue_max_size", 5),
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._publishers: dict[str, Any] = {}
        self._seen_latched: dict[str, deque[bytes]] = {}
        self._service_servers: dict[str, Any] = {}
        self._service_timeout: float = params.get("service_timeout", 5.0)
        self._action_servers: dict[str, Any] = {}
        self._action_timeout: float = params.get("action_timeout", 5.0)
        self._pending_goals: dict[int, dict[str, Any]] = {}
        self._request_to_goal_id: dict[int, int] = {}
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
            self.handle_action_goal_response(msg_id, payload)
        elif msg_type == MsgType.ACT_FEEDBACK:
            self.handle_action_feedback(msg_id, payload)
        elif msg_type == MsgType.ACT_RESULT:
            self.handle_action_result(msg_id, payload)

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

        if remote_name.startswith(f"/{self.hostname}/") or remote_name.startswith(f"{self.hostname}/"):
            local_name = remote_name[len(self.hostname) + 1 :]
        elif remote_name.startswith("/"):
            local_name = f"/{sender_hostname}{remote_name}"
        else:
            local_name = f"/{sender_hostname}/{remote_name}"

        if ad_type == MsgType.SRV_REQ:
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

        elif ad_type == MsgType.ACT_GOAL:
            if local_name in self._action_servers:
                return

            try:
                act_cls = get_action(interface_type)
            except Exception as e:
                self.node.get_logger().error(f"Could not get action class for type {interface_type} with error {e}")
                return

            remote_name_bytes = remote_name.encode("utf-8")
            header = bytes([MsgType.ACT_GOAL]) + struct.pack("!H", len(remote_name_bytes)) + remote_name_bytes

            def goal_callback(goal_request):
                raw_goal = serialize_message(goal_request)
                entry = {
                    "act_cls": act_cls,
                    "accepted_event": threading.Event(),
                    "done_future": Future(executor=self.node.executor),
                    "accepted": None,
                    "goal_handle": None,
                    "feedback": [],
                    "result": None,
                }
                with self._pending_lock:
                    goal_id = self.udp_transport.send(header + raw_goal, source)
                    self._pending_goals[goal_id] = entry
                    self._request_to_goal_id[id(goal_request)] = goal_id
                if not entry["accepted_event"].wait(timeout=self._action_timeout) or not entry["accepted"]:
                    with self._pending_lock:
                        self._pending_goals.pop(goal_id, None)
                        self._request_to_goal_id.pop(id(goal_request), None)
                    self.node.get_logger().warning(f"Action goal for {local_name} was not accepted or timed out")
                    return GoalResponse.REJECT
                return GoalResponse.ACCEPT

            def cancel_callback(goal_handle):
                with self._pending_lock:
                    goal_id = self._request_to_goal_id.get(id(goal_handle.request))
                if goal_id is None:
                    return CancelResponse.REJECT
                self.udp_transport.send(bytes([MsgType.ACT_CANCEL]), source, goal_id)
                return CancelResponse.ACCEPT

            async def execute_callback(goal_handle):
                req_id = id(goal_handle.request)
                with self._pending_lock:
                    goal_id = self._request_to_goal_id.get(req_id)
                    entry = self._pending_goals.get(goal_id) if goal_id is not None else None
                    if goal_id is None or entry is None:
                        self._request_to_goal_id.pop(req_id, None)
                        goal_handle.abort()
                        return act_cls.Result()
                    entry["goal_handle"] = goal_handle
                    queued_feedback = list(entry["feedback"])
                    entry["feedback"].clear()
                for raw_feedback in queued_feedback:
                    try:
                        goal_handle.publish_feedback(deserialize_message(raw_feedback, act_cls.Feedback))
                    except Exception as e:
                        self.node.get_logger().error(f"Could not deserialize feedback for action {local_name} with error {e}")
                await entry["done_future"]
                with self._pending_lock:
                    self._pending_goals.pop(goal_id, None)
                    self._request_to_goal_id.pop(req_id, None)
                status, raw_result = entry["result"]
                try:
                    result_msg = deserialize_message(raw_result, act_cls.Result)
                except Exception as e:
                    self.node.get_logger().error(f"Could not deserialize result for action {local_name} with error {e}")
                    goal_handle.abort()
                    return act_cls.Result()
                if status == GoalStatus.STATUS_SUCCEEDED:
                    goal_handle.succeed()
                elif status == GoalStatus.STATUS_CANCELED:
                    goal_handle.canceled()
                else:
                    goal_handle.abort()
                return result_msg

            self._action_servers[local_name] = ActionServer(
                self.node,
                act_cls,
                local_name,
                execute_callback=execute_callback,
                goal_callback=goal_callback,
                cancel_callback=cancel_callback,
            )
            self.node.get_logger().info(f"Created action server for {local_name} with type {interface_type}")

    def handle_topic(self, sender_hostname: str, payload: bytes):
        if len(payload) < 5:
            return
        transient_local, name_len, type_len = struct.unpack("!BHH", payload[:5])
        header_end = 5 + name_len + type_len
        if len(payload) < header_end:
            return
        name = payload[5 : 5 + name_len].decode("utf-8")
        topic_type = payload[5 + name_len : header_end].decode("utf-8")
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
            qos_profile = self._latched_qos if transient_local else self._qos
            self._publishers[name] = self.node.create_publisher(msg_cls, name, qos_profile=qos_profile)
            self.node.get_logger().info(f"Created publisher for topic {name} with type {topic_type}")
        pub = self._publishers[name]
        if pub is not None:
            if transient_local:
                seen = self._seen_latched.setdefault(name, deque(maxlen=self._latched_qos.depth))
                if raw_msg in seen:
                    return
                seen.append(raw_msg)
            pub.publish(raw_msg)

    def handle_service_response(self, msg_id: int, payload: bytes):
        with self._pending_lock:
            pending = self._pending_requests.pop(msg_id, None)
        if pending is None:
            return
        event, result_container = pending
        result_container[0] = payload
        event.set()

    def handle_action_goal_response(self, msg_id: int, payload: bytes):
        accepted = bool(payload[0]) if payload else False
        with self._pending_lock:
            entry = self._pending_goals.get(msg_id)
            if entry is None:
                return
            entry["accepted"] = accepted
            entry["accepted_event"].set()

    def handle_action_feedback(self, msg_id: int, payload: bytes):
        with self._pending_lock:
            entry = self._pending_goals.get(msg_id)
            if entry is None:
                return
            act_cls = entry["act_cls"]
            goal_handle = entry["goal_handle"]
            if goal_handle is None:
                entry["feedback"].append(payload)
                return
        try:
            goal_handle.publish_feedback(deserialize_message(payload, act_cls.Feedback))
        except Exception as e:
            self.node.get_logger().error(f"Could not deserialize feedback for action with error {e}")

    def handle_action_result(self, msg_id: int, payload: bytes):
        if len(payload) < 1:
            return
        status = struct.unpack_from("!b", payload)[0]
        raw_result = payload[1:]
        with self._pending_lock:
            entry = self._pending_goals.get(msg_id)
            if entry is None:
                return
            entry["result"] = (status, raw_result)
            if entry["accepted"] is None:
                entry["accepted"] = True
                entry["accepted_event"].set()
            if not entry["done_future"].done():
                entry["done_future"].set_result(None)