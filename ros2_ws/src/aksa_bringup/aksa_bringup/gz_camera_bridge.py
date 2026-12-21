"""Bridge the simulated RGB and thermal cameras from Gazebo Harmonic to ROS 2.

ros_gz_bridge cannot be used: the installed ROS packages are the Fortress build
(ignition-transport11) and do not speak to Gazebo Harmonic (gz-transport13). This node
subscribes with the gz-transport13 Python bindings and republishes sensor_msgs/Image.

Topics (reliable QoS, so RViz and perception nodes can both subscribe):
  /aksa/rgb/image_raw      rgb8     1280x960
  /aksa/thermal/image_raw  mono16   640x480, raw counts, 0.01 K per count (kelvin = value / 100)
  /aksa/thermal/image_vis  rgb8     640x480, false-colour view for humans (RViz); see parameters

Both cameras share one optical axis and the same horizontal FOV (1.396 rad), pointing
straight down from the fuselage, so thermal pixel (u, v) maps to RGB pixel (2u, 2v).
header.frame_id is camera_link. header.stamp is Gazebo SIMULATION time, copied from the
Gazebo frame (not the ROS wall clock). RGB and thermal frames rendered in the same simulation
step carry identical stamps, so consumers can pair them by exact stamp.
PX4 runs on simulation time too, but the XRCE time sync shifts /fmu/out timestamps to ROS
time. To convert back (both in microseconds, from /fmu/out/timesync_status):
    sim_time = px4_message.timestamp_sample + timesync_status.estimated_offset
Conversion only runs while somebody subscribes to the corresponding topic.

Parameters: vis_min_k (default 283.0) and vis_max_k (318.0) set the temperature range of the
false-colour thermal view; ambient ground is ~287 K, a person ~309 K.
"""
import array

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from gz.msgs10.image_pb2 import Image as GzImage
from gz.transport13 import Node as GzNode

GZ_RGB_TOPIC = "/aksa/rgb/image_raw"
GZ_THERMAL_TOPIC = "/aksa/thermal/image_raw"
FRAME_ID = "camera_link"
KELVIN_PER_COUNT = 0.01


def make_palette():
    """256x3 uint8 'inferno-like' palette: black, purple, red-orange, yellow, white."""
    stops = np.array([0.0, 0.25, 0.5, 0.75, 1.0])
    colors = np.array(
        [[0, 0, 4], [87, 16, 110], [188, 55, 84], [249, 142, 9], [252, 255, 164]], dtype=np.float64
    )
    x = np.linspace(0.0, 1.0, 256)
    return np.stack([np.interp(x, stops, colors[:, c]) for c in range(3)], axis=1).astype(np.uint8)


class GzCameraBridge(Node):
    def __init__(self):
        super().__init__("gz_camera_bridge")
        self.declare_parameter("vis_min_k", 283.0)
        self.declare_parameter("vis_max_k", 318.0)
        self.vis_min = self.get_parameter("vis_min_k").value
        self.vis_max = self.get_parameter("vis_max_k").value
        self.palette = make_palette()

        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.rgb_pub = self.create_publisher(Image, "/aksa/rgb/image_raw", qos)
        self.thermal_pub = self.create_publisher(Image, "/aksa/thermal/image_raw", qos)
        self.vis_pub = self.create_publisher(Image, "/aksa/thermal/image_vis", qos)

        self.counts = {"rgb": 0, "thermal": 0}
        self.gz = GzNode()
        self.gz.subscribe(GzImage, GZ_RGB_TOPIC, self._on_rgb)
        self.gz.subscribe(GzImage, GZ_THERMAL_TOPIC, self._on_thermal)
        self.create_timer(10.0, self._report)
        self.get_logger().info(f"Bridging {GZ_RGB_TOPIC} and {GZ_THERMAL_TOPIC} from Gazebo")

    def _image(self, stamp, width, height, encoding, step, data):
        msg = Image()
        msg.header.stamp.sec = stamp.sec
        msg.header.stamp.nanosec = stamp.nsec
        msg.header.frame_id = FRAME_ID
        msg.width, msg.height, msg.encoding, msg.step = width, height, encoding, step
        msg.is_bigendian = 0
        # array.array is the fast path: assigning bytes makes rclpy validate every element
        # (about 260 ms for one 1280x960 RGB frame, enough to fall behind at 10 Hz and leak memory).
        msg.data = array.array("B", data)
        return msg

    def _on_rgb(self, m):
        self.counts["rgb"] += 1
        if self.rgb_pub.get_subscription_count() == 0:
            return
        self.rgb_pub.publish(self._image(
            m.header.stamp, m.width, m.height, "rgb8", m.width * 3, bytes(m.data)))

    def _on_thermal(self, m):
        self.counts["thermal"] += 1
        want_raw = self.thermal_pub.get_subscription_count() > 0
        want_vis = self.vis_pub.get_subscription_count() > 0
        if not (want_raw or want_vis):
            return
        raw = bytes(m.data)
        if want_raw:
            self.thermal_pub.publish(self._image(
                m.header.stamp, m.width, m.height, "mono16", m.width * 2, raw))
        if want_vis:
            kelvin = np.frombuffer(raw, dtype=np.uint16).astype(np.float32) * KELVIN_PER_COUNT
            norm = (kelvin - self.vis_min) / max(self.vis_max - self.vis_min, 1e-6)
            idx = (np.clip(norm, 0.0, 1.0) * 255.0).astype(np.uint8)
            rgb = self.palette[idx].reshape(m.height, m.width, 3)
            self.vis_pub.publish(self._image(
                m.header.stamp, m.width, m.height, "rgb8", m.width * 3, rgb.tobytes()))

    def _report(self):
        if self.counts["rgb"] == 0 or self.counts["thermal"] == 0:
            self.get_logger().warn(
                f"No frames from Gazebo yet (rgb={self.counts['rgb']}, thermal={self.counts['thermal']}); "
                "is the world running and the vehicle spawned?",
                throttle_duration_sec=30.0,
            )


def main():
    rclpy.init()
    node = GzCameraBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
