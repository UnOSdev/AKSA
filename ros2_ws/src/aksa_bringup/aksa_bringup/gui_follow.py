#!/usr/bin/env python3
"""Make the Gazebo GUI camera chase the plane (third-person view).

PX4 asks for this only once, right after spawning the plane, usually before our GUI is ready, so
the request is lost. This node repeats it until the GUI reports that it is following the plane,
then exits, so the view can still be changed by hand afterwards.
"""

import rclpy
from rclpy.node import Node
from gz.msgs10.cameratrack_pb2 import CameraTrack
from gz.transport13 import Node as GzNode

CONFIRMATIONS_NEEDED = 3
GIVE_UP_AFTER_TICKS = 180  # one tick per second


class GuiFollow(Node):
    def __init__(self):
        super().__init__("gui_follow")
        self.target = self.declare_parameter("target", "rc_cessna_0").value
        # Camera position in metres relative to the plane: x forward, y left, z up
        offset = self.declare_parameter("offset", [-4.0, 0.0, 1.2]).value

        self.request = CameraTrack()
        self.request.track_mode = CameraTrack.FOLLOW
        self.request.follow_target.name = self.target
        self.request.follow_offset.x = offset[0]
        self.request.follow_offset.y = offset[1]
        self.request.follow_offset.z = offset[2]
        # Gazebo 8 swaps these two in follow mode: track_pgain smooths the camera position
        # (default 0.01, which trails this plane by about 30 m) and follow_pgain its rotation.
        self.request.track_pgain = 1.0
        self.request.follow_pgain = 1.0

        self.status = None
        self.confirmations = 0
        self.ticks = 0
        self.done = False

        self.gz_node = GzNode()
        self.publisher = self.gz_node.advertise("/gui/track", CameraTrack)
        self.gz_node.subscribe(CameraTrack, "/gui/currently_tracked", self.status_callback)
        self.timer = self.create_timer(1.0, self.timer_callback)

    def status_callback(self, msg):
        self.status = msg

    def timer_callback(self):
        # The GUI clears the target name if it cannot find the model yet. A name that is still
        # there a second after the request therefore means the camera is following.
        status, self.status = self.status, None
        if status is not None and status.follow_target.name == self.target:
            self.confirmations += 1
        else:
            self.confirmations = 0

        if self.confirmations >= CONFIRMATIONS_NEEDED:
            self.get_logger().info(f"Gazebo camera is following {self.target}")
            self.done = True
            return

        self.ticks += 1
        if self.ticks > GIVE_UP_AFTER_TICKS:
            self.get_logger().warning(
                f"Gazebo GUI never started following {self.target}, giving up"
            )
            self.done = True
        elif self.confirmations == 0:
            self.publisher.publish(self.request)


def main(args=None):
    rclpy.init(args=args)
    node = GuiFollow()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
