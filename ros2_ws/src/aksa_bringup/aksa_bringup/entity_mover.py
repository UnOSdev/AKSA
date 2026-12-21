"""Move the simulated human/animal models along the schedules of a scenario file.

Gazebo actors are not used (see tools/generate_forest_world.py), so this node
teleports the kinematic entity models with the world's set_pose_vector service.
Entity poses are a pure function of Gazebo *simulation* time, so a scenario is
repeatable regardless of wall-clock speed or pauses. Their height follows the
terrain file named by the scenario.

The scenario JSON (written by the world generator) is also the ground truth:
it lists every entity, its kind, its apparent temperature and its waypoints
(time s, x m, y m, yaw rad; ENU world frame).

ros_gz_bridge cannot be used here: the installed ROS packages are the Fortress
build and do not speak to Gazebo Harmonic, so this talks to gz-transport13
directly through its Python bindings.

Why the clock is read in a child process: a Python subscription callback in the
same process as a blocking gz-transport request() makes the request time out
(measured: 7 of 30 requests failed with the clock subscribed, 0 of 90 without;
inside the rclpy node all of them failed). The callback needs the GIL while
request() waits for its reply, so the child process owns the subscription and
shares the latest sim time through shared memory.
"""
import bisect
import json
import math
import multiprocessing as mp
import os
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

from aksa_bringup.terrain import Terrain


def pose_at(waypoints, t):
    """Interpolate (x, y, yaw) on a looping [[t, x, y, yaw], ...] schedule."""
    period = waypoints[-1][0]
    t = t % period if period > 0 else 0.0
    times = [w[0] for w in waypoints]
    i = min(max(bisect.bisect_right(times, t) - 1, 0), len(waypoints) - 2)
    t0, x0, y0, yaw0 = waypoints[i]
    t1, x1, y1, _ = waypoints[i + 1]
    a = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
    return x0 + a * (x1 - x0), y0 + a * (y1 - y0), yaw0


def _clock_reader(world, shared):
    """Child process: keep `shared` (a double) at the latest Gazebo sim time in seconds."""
    node = GzNode()

    def on_clock(msg):
        shared.value = msg.sim.sec + msg.sim.nsec * 1e-9

    node.subscribe(Clock, f"/world/{world}/clock", on_clock)
    while True:
        time.sleep(1.0)


class EntityMover(Node):
    def __init__(self):
        super().__init__("entity_mover")
        self.declare_parameter("scenario", "")
        self.declare_parameter("rate_hz", 10.0)
        path = self.get_parameter("scenario").value
        if not path:
            raise RuntimeError("parameter 'scenario' (path to the scenario JSON) is required")
        with open(path) as f:
            scenario = json.load(f)
        self.world = scenario["world"]
        self.entities = scenario["entities"]
        self.terrain = Terrain.load(os.path.join(os.path.dirname(path), scenario["terrain"]))

        self._sim_clock = mp.get_context("spawn").Value("d", -1.0)
        self._clock_proc = mp.get_context("spawn").Process(
            target=_clock_reader, args=(self.world, self._sim_clock), daemon=True
        )
        self._clock_proc.start()
        self.gz = GzNode()
        self.service = f"/world/{self.world}/set_pose_vector"
        self.ok_logged = False
        self.create_timer(1.0 / self.get_parameter("rate_hz").value, self._tick)
        self.get_logger().info(
            f"Moving {len(self.entities)} entities in world '{self.world}' from {path}"
        )

    @property
    def sim_time(self):
        t = self._sim_clock.value
        return t if t >= 0.0 else None

    def _tick(self):
        if self.sim_time is None:
            self.get_logger().warn(
                f"No clock on /world/{self.world}/clock yet", throttle_duration_sec=5.0
            )
            return
        req = Pose_V()
        for e in self.entities:
            x, y, yaw = pose_at(e["waypoints"], self.sim_time)
            p = req.pose.add()
            p.name = e["name"]
            p.position.x, p.position.y, p.position.z = x, y, self.terrain.height(x, y)
            p.orientation.z, p.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        ok, rep = self.gz.request(self.service, req, Pose_V, Boolean, 500)
        if not (ok and rep.data):
            self.get_logger().warn(
                f"{self.service} failed (ok={ok}); are the entity models in the world?",
                throttle_duration_sec=5.0,
            )
        elif not self.ok_logged:
            self.ok_logged = True
            self.get_logger().info(f"First pose update applied at sim t={self.sim_time:.1f} s")


def main():
    rclpy.init()
    node = EntityMover()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._clock_proc.terminate()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
