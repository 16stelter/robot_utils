import os
import yaml
import select
import threading

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from ament_index_python.packages import get_package_share_directory

from udp_bridge.client import BridgeClient
from udp_bridge.server import BridgeServer
from udp_bridge.udp_transport import UdpTransport

from udp_bridge.common import MsgType, CLIENT_TYPES, SERVER_TYPES

class UdpBridge:
    def __init__(self, node: Node):
        self.node = node
        node.declare_parameter("config_file", os.path.join(get_package_share_directory("udp_bridge"), "config", "udp_bridge.yaml"))
        config_file = node.get_parameter("config_file").value
        with open(config_file, "r") as f:
            self.params = yaml.safe_load(f) or {}

        self.udp_transport = UdpTransport(node, self.params)
        self.bridge_client = BridgeClient(node, self.udp_transport, self.params)
        if any(key in self.params for key in ["topics", "services", "actions"]):
            self.bridge_server = BridgeServer(node, self.udp_transport, self.params)

        self._stop_event = threading.Event()
        self._recv_thread = threading.Thread(target=self._recv_loop, daemon=True)
        self._recv_thread.start()

    def _recv_loop(self):
        while rclpy.ok() and not self._stop_event.is_set():
            try:
                readable, _, _ = select.select([self.udp_transport.sock], [], [], 0.1)
            except (OSError, ValueError):
                break
            if readable:
                for msg_id, sender_hostname, payload, source in self.udp_transport.receive():
                    if payload:
                        try:
                            msg_type = MsgType(payload[0])
                        except ValueError:
                            self.node.get_logger().warning(f"Unknown message type {payload[0]} received from {source}")
                            continue
                        if msg_type in CLIENT_TYPES:
                            self.bridge_client.handle_message(msg_type, msg_id, sender_hostname, payload[1:], source)
                        if hasattr(self, "bridge_server") and msg_type in SERVER_TYPES:
                            self.bridge_server.handle_message(msg_type, msg_id, sender_hostname, payload[1:], source)

    def close(self):
        self._stop_event.set()
        self._recv_thread.join(timeout=1.0)
        self.udp_transport.close()

def main(args=None):
    rclpy.init()
    node = Node("udp_bridge")
    bridge = UdpBridge(node)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.close()
        node.destroy_node()
        rclpy.shutdown()