"""Gimbal controller (spike 2026-12-02): keeps the camera pointing where we want, whatever the plane does.

The plane model has a roll joint (about the nose axis) and a pitch joint (about the left axis) under the
cameras (rc_cessna/model.sdf in the PX4 tree). This node reads the plane's attitude from PX4 and
publishes the joint angles to Gazebo (gz-transport13, a plain publish, no requests).

Modes (parameter `mode`):
  nadir  : the optical axis points straight down, in a banked turn too.
  fixed  : both joints 0 = the old camera fixed to the body (for comparison).
Look-at: a PointStamped on /aksa/gimbal/look_at (x = north, y = east, NED metres; the ground height is
taken from the world's terrain file) points the camera at that ground point (FOLLOW). A point with NaN
x goes back to the mode above. Joint limits are +-1.2 rad, so very flat views are clamped.

Output: /aksa/gimbal/joint_state (sensor_msgs/JointState, names gimbal_roll_joint and gimbal_pitch_joint,
radians, Gazebo FLU conventions; header.stamp = simulation time of the sample, 50 Hz). Perception needs it
to know where the camera really looks: the controller follows its command with an error of a few degrees.

Maths. PX4 attitude q rotates body FRD to NED. A wanted direction d_ned (unit vector, NED) becomes
d_frd = R^T d_ned, and in Gazebo's body frame (FLU) d_flu = (x, -y, -z). The camera axis for roll phi and
pitch theta (roll joint outside, pitch joint inside) is (-sin theta, sin phi cos theta, -cos phi cos theta)
in FLU, so theta = asin(-dx) and phi = atan2(dy, -dz). Joint limits are +-1.2 rad.
"""
import math

import rclpy
from geometry_msgs.msg import PointStamped
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition
from sensor_msgs.msg import JointState
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from aksa_bringup.terrain import Terrain
from gz.msgs10.double_pb2 import Double
from gz.msgs10.model_pb2 import Model as GzModel
from gz.transport13 import Node as GzNode

# The joints reach +-1.2 rad. Orbiting needs about 69-75 deg of roll relative to the body (bank + atan(R/h)).
# With the gimbal 0.08 m under the body the thermal image went completely blank from about 0.75 rad of total
# tilt on (2026-12-07, test_results/14_thermal_blank/tb1: 35 of 35 frames blank at pitch > 0.3 rad), so the
# limit was 0.72. With the gimbal 0.30 m under the body no frame was blank up to 1.16 rad (tb2, 2890 frames).
LIMIT = 1.15


def joint_angles(q, d_ned):
    """(roll, pitch) joint angles that point the camera axis along d_ned (unit vector, NED)."""
    w, x, y, z = q
    # rotation matrix body FRD -> NED
    r = (
        (1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
        (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
        (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)),
    )
    frd = [sum(r[row][col] * d_ned[row] for row in range(3)) for col in range(3)]  # R^T d
    dx, dy, dz = frd[0], -frd[1], -frd[2]  # FLU
    theta = math.asin(max(-1.0, min(1.0, -dx)))
    phi = math.atan2(dy, -dz)
    return max(-LIMIT, min(LIMIT, phi)), max(-LIMIT, min(LIMIT, theta))


class GimbalController(Node):
    def __init__(self):
        super().__init__("gimbal_controller")
        self.declare_parameter("model", "rc_cessna_0")
        self.declare_parameter("mode", "nadir")
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("world", "aksa_forest")
        self.declare_parameter("terrain", "")  # terrain json of the world, for the look-at height
        model = self.get_parameter("model").value
        self.gz = GzNode()
        self.roll_pub = self.gz.advertise(f"/model/{model}/aksa_gimbal_roll", Double)
        self.pitch_pub = self.gz.advertise(f"/model/{model}/aksa_gimbal_pitch", Double)
        self.q = None
        self.position = None  # NED
        self.look_at = None  # (north, east)
        terrain = self.get_parameter("terrain").value
        self.terrain = Terrain.load(terrain) if terrain else None
        self.joint_pub = self.create_publisher(JointState, "/aksa/gimbal/joint_state", 50)
        self.last_joint_stamp = -1.0
        world = self.get_parameter("world").value
        self.gz.subscribe(GzModel, f"/world/{world}/model/{model}/joint_state", self.on_joint_state)
        self.create_subscription(PointStamped, "/aksa/gimbal/look_at", self.on_look_at, 10)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1",
                                 self.on_position, qos_profile_sensor_data)
        self.create_subscription(VehicleAttitude, "/fmu/out/vehicle_attitude", self.on_attitude,
                                 qos_profile_sensor_data)
        self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.tick)
        self.get_logger().info(f"Gimbal controller, mode {self.get_parameter('mode').value}")

    def on_attitude(self, msg):
        self.q = tuple(float(v) for v in msg.q)

    def on_position(self, msg):
        self.position = (msg.x, msg.y, msg.z)

    def on_look_at(self, msg):
        if math.isnan(msg.point.x) or math.isnan(msg.point.y):
            self.look_at = None
        else:
            self.look_at = (msg.point.x, msg.point.y)

    def on_joint_state(self, msg):
        # called from a gz-transport thread; only a plain publish happens here
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        if stamp - self.last_joint_stamp < 0.02 and stamp >= self.last_joint_stamp:
            return
        self.last_joint_stamp = stamp
        positions = {j.name: j.axis1.position for j in msg.joint}
        if "gimbal_roll_joint" not in positions or "gimbal_pitch_joint" not in positions:
            return
        out = JointState()
        out.header.stamp.sec, out.header.stamp.nanosec = msg.header.stamp.sec, msg.header.stamp.nsec
        out.name = ["gimbal_roll_joint", "gimbal_pitch_joint"]
        out.position = [positions["gimbal_roll_joint"], positions["gimbal_pitch_joint"]]
        self.joint_pub.publish(out)

    def look_direction(self):
        """Unit vector (NED) from the plane to the look-at point on the ground, or None."""
        if self.look_at is None or self.position is None:
            return None
        north, east = self.look_at
        height = self.terrain.height(east, north) if self.terrain else 0.0  # ENU x = east
        d = (north - self.position[0], east - self.position[1], -height - self.position[2])
        norm = math.sqrt(sum(c * c for c in d))
        return tuple(c / norm for c in d) if norm > 1.0 else None

    def send(self, roll, pitch):
        for pub, value in ((self.roll_pub, roll), (self.pitch_pub, pitch)):
            m = Double()
            m.data = float(value)
            pub.publish(m)

    def tick(self):
        mode = self.get_parameter("mode").value
        if mode == "fixed":
            self.send(0.0, 0.0)
        elif self.q is not None:
            self.send(*joint_angles(self.q, self.look_direction() or (0.0, 0.0, 1.0)))


def main(args=None):
    rclpy.init(args=args)
    node = GimbalController()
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
