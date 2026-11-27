import random
import socket
import struct
import time
import threading
import hashlib
import os
import yaml
from collections import OrderedDict
from typing import Any

from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory

from udp_bridge.common import MsgType


FRAGMENT_HEADER = struct.Struct("!QIHH")  # Fragment header (network byte order):message sender, message id, fragment index, fragment count

class UdpTransport:
    def __init__(self, node: Node, params: dict[str, Any]):
        self.node = node
        self.params = params

        self.port = self.params["port"]
        self.hostname = self.params["hostname"]
        self.hostname_bytes = self.hostname.encode("utf-8")
        self.sender_id: int = int.from_bytes(hashlib.blake2b(self.hostname.encode("utf-8"), digest_size=8).digest(), "big")
        self.next_msg_id: int = random.randint(0, 0xFFFFFFFF)
        self.id_lock = threading.Lock()
        self.send_lock = threading.Lock()

        self.reassembly_timeout: float = self.params.get("reassembly_timeout", 2.0)
        self.reassembly_max_pending: int = self.params.get("reassembly_max_pending", 64)
        self.max_packet_size: int = self.params.get("max_packet_size", 1400) # 1400 bytes is smaller than the typical MTU of 1500 bytes, leaving some safety margin
        self.max_message_size: int = self.params.get("max_message_size", 64 * 1024 * 1024)
        self.pending: OrderedDict[tuple[Any, int], dict[str, Any]] = OrderedDict()
        self.last_purge: float = time.monotonic()

        self.sock = socket.socket(type=socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_SNDBUF,
            self.params.get("send_buffer_size", 8 * 1024 * 1024),
        )
        self.sock.setsockopt(
            socket.SOL_SOCKET,
            socket.SO_RCVBUF,
            self.params.get("receive_buffer_size", 8 * 1024 * 1024),
        )

        self.sock.bind(("0.0.0.0", self.port))
        self.sock.setblocking(False)

    def send(self, data: bytes, targets: list[str] | tuple[str, int], msg_id: int | None = None):
        msg_id, packets = self.split_into_packets(data, msg_id)
        target_list = [targets] if isinstance(targets, tuple) else targets

        with self.send_lock:
            for target in target_list:
                dest = target if isinstance(target, tuple) else (target, self.port)
                try:
                    for packet in packets:
                        self.sock.sendto(packet, dest)
                except Exception as e:
                    self.node.get_logger().error(f"Could not send data to {dest} with error {e}")
        return msg_id
        
    def receive(self):
        self.purge_pending()
        messages = []

        while True:
            try:
                packet, source = self.sock.recvfrom(65535)
                try:
                    result = self.reassemble(packet)
                except ValueError as e:
                    self.node.get_logger().warning(f"Ignoring invalid packet from {source}: {e}")
                    continue
                if result is not None:
                    msg_id, sender_hostname, msg = result
                    messages.append((msg_id, sender_hostname, msg, source))
            except (BlockingIOError, OSError) as e:
                break

        return messages

    def split_into_packets(self, data: bytes, msg_id: int | None = None):
        data = struct.pack("!H", len(self.hostname_bytes)) + self.hostname_bytes + data
        chunk_size = self.max_packet_size - FRAGMENT_HEADER.size
        count = max(1, -(-len(data) // chunk_size))
        if count > 0xFFFF:
            raise ValueError(
                f"message of {len(data)} bytes needs {count} fragments, but at most {0xFFFF} are supported"
            )

        if msg_id is None:
            with self.id_lock:
                msg_id = self.next_msg_id
                self.next_msg_id = (self.next_msg_id + 1) & 0xFFFFFFFF

        return msg_id, [
            FRAGMENT_HEADER.pack(self.sender_id, msg_id, index, count) + data[index * chunk_size : (index + 1) * chunk_size]
            for index in range(count)
        ]

    def reassemble(self, packet: bytes):
        if len(packet) < FRAGMENT_HEADER.size:
            raise ValueError("packet is shorter than the fragment header")

        sender_id, msg_id, index, count = FRAGMENT_HEADER.unpack_from(packet)
        if sender_id == self.sender_id:
            return None
        
        if count == 0 or index >= count:
            raise ValueError(f"invalid fragment header (index {index}, count {count})")

        chunk = packet[FRAGMENT_HEADER.size :]

        if count == 1:
            raw_msg = chunk
        else:
            key = (sender_id, msg_id)
            partial = self.pending.get(key)

            if partial is not None and partial["count"] != count:
                # same id but a different layout, so the old one must be stale
                del self.pending[key]
                partial = None

            if partial is None:
                if len(self.pending) >= self.reassembly_max_pending:
                    self.pending.popitem(last=False)  # drop the oldest incomplete message
                partial = {"count": count, "chunks": [None] * count, "received": 0, "size": 0, "first_seen": time.monotonic()}
                self.pending[key] = partial

            if partial["chunks"][index] is not None:
                return None  # duplicate fragment

            partial["chunks"][index] = chunk
            partial["received"] += 1
            partial["size"] += len(chunk)

            if partial["size"] > self.max_message_size:
                del self.pending[key]
                return None

            if partial["received"] < partial["count"]:
                return None

            del self.pending[key]
            raw_msg = b"".join(partial["chunks"])

        if len(raw_msg) < 2:
            raise ValueError("message does not contain enough bytes for the hostname length field")
        (hostname_len,) = struct.unpack_from("!H", raw_msg)
        if len(raw_msg) < 2 + hostname_len:
            raise ValueError("message does not contain enough bytes for the hostname")
        sender_hostname = raw_msg[2 : 2 + hostname_len].decode("utf-8")
        return msg_id, sender_hostname, raw_msg[2 + hostname_len :]

    def purge_pending(self):
        now = time.monotonic()
        if now - self.last_purge < 0.5:
            return
        self.last_purge = now

        expired = 0
        while self.pending:
            key, partial = next(iter(self.pending.items()))
            if now - partial["first_seen"] <= self.reassembly_timeout:
                break
            del self.pending[key]
            expired += 1

        if expired:
            self.node.get_logger().warning(
                f"Dropped {expired} incomplete message(s) because fragments were lost or arrived too late"
            )
        return

    def close(self):
        self.sock.close()