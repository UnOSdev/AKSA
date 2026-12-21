#!/usr/bin/env python3
"""Save paired RGB/thermal frames with Gazebo ground truth while the simulation runs.

Usage (workspace sourced, simulation running):
    GZ_IP=127.0.0.1 python3 capture_frames.py OUT_DIR --seconds 300

Writes OUT_DIR/rgb/<stamp_us>.png, OUT_DIR/thermal/<stamp_us>.png (16-bit, kelvin = value / 100),
OUT_DIR/frames.jsonl (one line per saved pair) and OUT_DIR/poses.jsonl (camera pose of every
pair received, saved or not). A pair is saved when a human or animal projects into the image
(at most one per --period of simulation time), plus one without any every --empty-period.
Poses are the true Gazebo poses interpolated at the image stamp, in the ENU world frame.
"""
import argparse
import bisect
import collections
import json
import math
import os
import time

import cv2
import message_filters
import numpy as np
import rclpy
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

HFOV = 1.396                      # rad, both cameras (rc_cessna/model.sdf)
CAM_OFFSET = (0.05, 0.0, -0.08)   # camera_link in the model frame
CAM_PITCH = math.pi / 2           # camera +x axis points down
VEHICLE = "rc_cessna_0"


def rot(q):
    """Rotation matrix of a (w, x, y, z) quaternion."""
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def camera_pose(vehicle):
    """World position and rotation matrix of the camera from the vehicle pose [x y z qw qx qy qz]."""
    r = rot(vehicle[3:7])
    c, s = math.cos(CAM_PITCH), math.sin(CAM_PITCH)
    mount = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    return vehicle[:3] + r @ CAM_OFFSET, r @ mount


def project(point, position, rotation, width, height):
    """Pixel (u, v) of a world point and its distance along the optical axis; None if behind."""
    p = rotation.T @ (np.asarray(point) - position)
    if p[0] <= 0.1:
        return None
    f = width / 2 / math.tan(HFOV / 2)
    return width / 2 - f * p[1] / p[0], height / 2 - f * p[2] / p[0], float(p[0])


class Recorder:
    def __init__(self, args):
        self.args = args
        self.poses = collections.deque(maxlen=600)   # (stamp, {name: pose}), about 10 s
        self.pending = collections.deque(maxlen=20)  # image pairs waiting for a newer pose
        self.last_saved = self.last_empty = -1e9
        self.saved = self.received = 0
        for sub in ("rgb", "thermal"):
            os.makedirs(os.path.join(args.out, sub), exist_ok=True)
        self.frames = open(os.path.join(args.out, "frames.jsonl"), "w")
        self.all_poses = open(os.path.join(args.out, "poses.jsonl"), "w")

    def on_poses(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        found = {}
        for p in msg.pose:
            if p.name == VEHICLE or p.name.startswith(("human_", "animal_")):
                o, x = p.orientation, p.position
                found[p.name] = np.array([x.x, x.y, x.z, o.w, o.x, o.y, o.z])
        self.poses.append((stamp, found))

    def interpolate(self, name, stamp):
        history = [(t, d[name]) for t, d in list(self.poses) if name in d]
        times = [t for t, _ in history]
        i = bisect.bisect_left(times, stamp)
        if i == 0 or i == len(times):
            return None
        (t0, a), (t1, b) = history[i - 1], history[i]
        if np.dot(a[3:], b[3:]) < 0:
            b = np.concatenate([b[:3], -b[3:]])
        return a + (b - a) * ((stamp - t0) / (t1 - t0))

    def process(self):
        while self.pending and self.poses:
            rgb, thermal = self.pending[0]
            stamp = rgb.header.stamp.sec + rgb.header.stamp.nanosec * 1e-9
            if self.poses[-1][0] <= stamp:
                return
            self.pending.popleft()
            vehicle = self.interpolate(VEHICLE, stamp)
            if vehicle is None:
                continue
            position, rotation = camera_pose(vehicle)
            record = {"stamp_us": round(stamp * 1e6), "camera": position.tolist(),
                      "rotation": rotation.tolist(), "entities": {}}
            self.all_poses.write(json.dumps(record) + "\n")
            names = {n for _, d in list(self.poses)[-5:] for n in d if n != VEHICLE}
            for name in sorted(names):
                pose = self.interpolate(name, stamp)
                if pose is None:
                    continue
                uv = project(pose[:3] + (0, 0, 0.8), position, rotation, rgb.width, rgb.height)
                if uv and 0 <= uv[0] < rgb.width and 0 <= uv[1] < rgb.height:
                    record["entities"][name] = {"pose": pose.tolist(), "uv": uv[:2],
                                                "depth": uv[2]}
            if record["entities"]:
                if stamp - self.last_saved < self.args.period - 1e-6:
                    continue
                self.last_saved = stamp
            else:
                if stamp - self.last_empty < self.args.empty_period:
                    continue
                self.last_empty = stamp
            self.save(record, rgb, thermal)

    def save(self, record, rgb, thermal):
        name = f"{record['stamp_us']:012d}.png"
        color = np.frombuffer(rgb.data, np.uint8).reshape(rgb.height, rgb.width, 3)
        heat = np.frombuffer(thermal.data, np.uint16).reshape(thermal.height, thermal.width)
        fast = [cv2.IMWRITE_PNG_COMPRESSION, 1]
        cv2.imwrite(os.path.join(self.args.out, "rgb", name), color[..., ::-1], fast)
        cv2.imwrite(os.path.join(self.args.out, "thermal", name), heat, fast)
        record["file"] = name
        self.frames.write(json.dumps(record) + "\n")
        self.saved += 1


def main():
    ap = argparse.ArgumentParser(
        description="Save paired RGB/thermal frames with Gazebo ground truth.")
    ap.add_argument("out")
    ap.add_argument("--seconds", type=float, default=300.0, help="wall-clock recording time")
    ap.add_argument("--period", type=float, default=0.5, help="sim seconds between saved frames")
    ap.add_argument("--empty-period", type=float, default=5.0)
    ap.add_argument("--world", default="aksa_forest")
    args = ap.parse_args()

    recorder = Recorder(args)
    gz = GzNode()
    gz.subscribe(Pose_V, f"/world/{args.world}/dynamic_pose/info", recorder.on_poses)
    rclpy.init()
    node = rclpy.create_node("capture_frames")
    subs = [message_filters.Subscriber(node, Image, topic, qos_profile=QoSProfile(depth=5))
            for topic in ("/aksa/rgb/image_raw", "/aksa/thermal/image_raw")]

    def on_pair(rgb, thermal):
        recorder.received += 1
        recorder.pending.append((rgb, thermal))

    message_filters.TimeSynchronizer(subs, 10).registerCallback(on_pair)
    end = time.time() + args.seconds
    try:
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            recorder.process()
    finally:
        recorder.frames.close()
        recorder.all_poses.close()
        print(f"received {recorder.received} pairs, saved {recorder.saved} to {args.out}")
        rclpy.shutdown()


if __name__ == "__main__":
    main()
