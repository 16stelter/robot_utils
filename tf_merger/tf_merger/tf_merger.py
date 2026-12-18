import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage

import math
import yaml

class TfMerger(Node):
    def __init__(self):
        super().__init__('tf_merger')
        self.declare_parameter("config_paths", [""])
        config_paths = self.get_parameter("config_paths").value
        self.config = {"trees": []}
        for config_path in config_paths:
            if not config_path:
                continue
            with open(config_path) as c:
                data = yaml.safe_load(c)
                self.config["trees"].append({
                    "namespace": data["name"],
                    "position": {
                        "x": float(data["spawn_x"]),
                        "y": float(data["spawn_y"]),
                        "z": 0.0,
                    },
                    "orientation": {
                        "x": 0.0,
                        "y": 0.0,
                        "z": math.sin(math.pi / 4.0),
                        "w": math.cos(math.pi / 4.0),
                    },
                })

        self.received_tfs = {}
        self.received_static_tfs = {}
        self.odom_offsets = {}
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.static_broadcaster = tf2_ros.StaticTransformBroadcaster(self)

        self.subscribers = []
        qos = QoSProfile(depth=10)
        qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        for tree in self.config["trees"]:
            ns = tree["namespace"]
            self.received_tfs[f'{ns}/tf'] = []
            self.received_static_tfs[f'{ns}/tf_static'] = []
            tf_sub = self.create_subscription(TFMessage, f'{ns}/tf', lambda msg, t=f'{ns}/tf': self.tf_callback(msg, t), 10)
            tf_static_sub = self.create_subscription(TFMessage, f'{ns}/tf_static', lambda msg, t=f'{ns}/tf_static': self.tf_static_callback(msg, t), qos)
            self.subscribers.extend([tf_sub, tf_static_sub])

        self.timer = self.create_timer(0.05, self.publish_merged_tf)

    def tf_callback(self, msg, t):
        ns_prefix = t.rsplit('/', 1)[0].strip('/')
        for tf in msg.transforms:
            if t not in self.odom_offsets:
                frame_id = tf.header.frame_id.lstrip('/')
                child_frame_id = tf.child_frame_id.lstrip('/')
                prefixed_frame_id = f"{ns_prefix}/{frame_id}" if ns_prefix and not frame_id.startswith(f"{ns_prefix}/") else frame_id
                prefixed_child_frame_id = f"{ns_prefix}/{child_frame_id}" if ns_prefix and not child_frame_id.startswith(f"{ns_prefix}/") else child_frame_id
                if prefixed_frame_id == f"{ns_prefix}/odom" and prefixed_child_frame_id == f"{ns_prefix}/base_link":
                    r = tf.transform.rotation
                    norm = math.sqrt(r.x * r.x + r.y * r.y + r.z * r.z + r.w * r.w)
                    if norm > 0.0:
                        inv_q = (-r.x / norm, -r.y / norm, -r.z / norm, r.w / norm)
                    else:
                        inv_q = (0.0, 0.0, 0.0, 1.0)
                    self.odom_offsets[t] = (
                        tf.transform.translation.x,
                        tf.transform.translation.y,
                        tf.transform.translation.z,
                        inv_q,
                    )
            existing = [x for x in self.received_tfs[t] if x.child_frame_id == tf.child_frame_id]
            if existing:
                self.received_tfs[t].remove(existing[0])
            self.received_tfs[t].append(tf)

    def tf_static_callback(self, msg, t):
        ns = t.rsplit('/', 1)[0].strip('/')
        updated = False
        for tf in msg.transforms:
            existing = [x for x in self.received_static_tfs[t] if x.child_frame_id == tf.child_frame_id]
            if existing:
                self.received_static_tfs[t].remove(existing[0])
            self.received_static_tfs[t].append(tf)
            updated = True

        if updated:
            for tf in self.received_static_tfs[t]:
                frame_id = tf.header.frame_id.lstrip('/')
                child_frame_id = tf.child_frame_id.lstrip('/')
                tf_copy = TransformStamped()
                tf_copy.header.stamp = rclpy.time.Time().to_msg() # 0
                tf_copy.header.frame_id = f"{ns}/{frame_id}" if ns and not frame_id.startswith(f"{ns}/") else frame_id
                tf_copy.child_frame_id = f"{ns}/{child_frame_id}" if ns and not child_frame_id.startswith(f"{ns}/") else child_frame_id
                tf_copy.transform = tf.transform
                self.static_broadcaster.sendTransform(tf_copy)

    def publish_merged_tf(self):
        now = self.get_clock().now().to_msg()
        for tree in self.config["trees"]:
            ns = tree["namespace"]
            ns_prefix = ns.strip('/')
            odom= f"{ns_prefix}/odom"

            t_world_odom = TransformStamped()
            t_world_odom.header.stamp = now
            t_world_odom.header.frame_id = "world"
            t_world_odom.child_frame_id = odom
            t_world_odom.transform.translation.x = tree["position"]["x"]
            t_world_odom.transform.translation.y = tree["position"]["y"]
            t_world_odom.transform.translation.z = tree["position"]["z"]
            t_world_odom.transform.rotation.x = tree["orientation"]["x"]
            t_world_odom.transform.rotation.y = tree["orientation"]["y"]
            t_world_odom.transform.rotation.z = tree["orientation"]["z"]
            t_world_odom.transform.rotation.w = tree["orientation"]["w"]
            self.tf_broadcaster.sendTransform(t_world_odom)

            for tf in self.received_tfs.get(f"{ns}/tf", []):
                frame_id = tf.header.frame_id.lstrip('/')
                child_frame_id = tf.child_frame_id.lstrip('/')
                prefixed_frame_id = f"{ns_prefix}/{frame_id}" if ns_prefix and not frame_id.startswith(f"{ns_prefix}/") else frame_id
                prefixed_child_frame_id = f"{ns_prefix}/{child_frame_id}" if ns_prefix and not child_frame_id.startswith(f"{ns_prefix}/") else child_frame_id
                if prefixed_child_frame_id == odom:
                    continue
                tf_copy = TransformStamped()
                tf_copy.header.stamp = now
                tf_copy.header.frame_id = prefixed_frame_id
                tf_copy.child_frame_id = prefixed_child_frame_id
                if prefixed_frame_id == odom and prefixed_child_frame_id == f"{ns_prefix}/base_link" and f"{ns}/tf" in self.odom_offsets:
                    ox, oy, oz, (ix, iy, iz, iw) = self.odom_offsets[f"{ns}/tf"]
                    dx = tf.transform.translation.x - ox
                    dy = tf.transform.translation.y - oy
                    dz = tf.transform.translation.z - oz
                    tx = 2.0 * (iy * dz - iz * dy)
                    ty = 2.0 * (iz * dx - ix * dz)
                    tz = 2.0 * (ix * dy - iy * dx)
                    tf_copy.transform.translation.x = dx + iw * tx + (iy * tz - iz * ty)
                    tf_copy.transform.translation.y = dy + iw * ty + (iz * tx - ix * tz)
                    tf_copy.transform.translation.z = dz + iw * tz + (ix * ty - iy * tx)
                    r = tf.transform.rotation
                    tf_copy.transform.rotation.x = iw * r.x + ix * r.w + iy * r.z - iz * r.y
                    tf_copy.transform.rotation.y = iw * r.y - ix * r.z + iy * r.w + iz * r.x
                    tf_copy.transform.rotation.z = iw * r.z + ix * r.y - iy * r.x + iz * r.w
                    tf_copy.transform.rotation.w = iw * r.w - ix * r.x - iy * r.y - iz * r.z
                else:
                    tf_copy.transform = tf.transform
                self.tf_broadcaster.sendTransform(tf_copy)


def main(args=None):
    rclpy.init(args=args)
    node = TfMerger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()