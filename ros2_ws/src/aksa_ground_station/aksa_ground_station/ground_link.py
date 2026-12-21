"""The ground station's side of the radio link, without any GUI.

GroundLink is a ROS node that
  * keeps the picture the operator sees: mission status, detected targets, the plane, the planned path,
    the camera footprint and the FOLLOW markers (all taken from topics the other nodes already publish);
  * sends commands to the mission_manager and keeps a record of every one: when it was sent, which
    acknowledgements came back and how long they took (the response times of the project's metrics);
  * sends a command again (same id, the mission_manager answers a repeated id again and does not
    execute it twice) when no answer arrives within `retransmit_s`;
  * writes every command event to a CSV file.

The Qt window and the benchmark script both use this class, so what is measured is what the operator uses.
Coordinates are NED metres (north, east), as in the messages. The planner's markers carry the same
numbers: x = north, y = east, z = up.
"""
import collections
import csv
import math
import os
import statistics
import time
from dataclasses import dataclass, field

from aksa_interfaces.msg import CommandAck, Detection, MissionCommand, MissionStatus
import cv2
import numpy as np
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker, MarkerArray

COMMAND_NAMES = {
    MissionCommand.FOLLOW: "FOLLOW",
    MissionCommand.CONTINUE_SEARCH: "CONTINUE_SEARCH",
    MissionCommand.RETURN_HOME: "RETURN_HOME",
    MissionCommand.SET_AREA: "SET_AREA",
}
ACK_NAMES = {CommandAck.ACCEPTED: "ACCEPTED", CommandAck.REJECTED: "REJECTED",
             CommandAck.DONE: "DONE", CommandAck.FAILED: "FAILED"}
STALE_SECONDS = 2.0     # a drawn marker that was not refreshed for this long is dropped
ALIVE_SECONDS = 3.0     # no mission status for this long: the mission_manager is gone
NO_ANSWER_SECONDS = 4.0  # a command without any answer after this long counts as lost
TRAIL_POINTS = 400
CAMERA_TOPICS = {"rgb": "/aksa/perception/rgb_view", "thermal": "/aksa/perception/thermal_view"}
CAMERA_MAX_WIDTH = 640  # the RGB view is 1280 px wide: shrink it on arrival, the window shows it small


class SimClock:
    """Estimate of the simulation time now, from the newest detection stamp and the wall time it arrived.

    Detections are kept for late joiners, so a replay after the ground station starts arrives all at once:
    judging their age by arrival time would show old targets as fresh. Their own stamps (simulation time
    of the last sighting) are compared with the newest stamp instead (valid while the simulation runs
    in real time, as it does here)."""

    def __init__(self):
        self.stamp = None
        self.wall = 0.0
        self.created = time.time()

    def update(self, stamp):
        """Anchor on the newest stamp. A stamp far in the past is a replay, unless the window has been
        running a while: then the simulation was restarted and time began again."""
        restarted = self.stamp is not None and stamp < self.stamp - 60.0 and time.time() - self.created > 10.0
        if self.stamp is None or stamp > self.stamp or restarted:
            self.stamp, self.wall = stamp, time.time()

    def now(self, wall=None):
        return None if self.stamp is None else self.stamp + ((time.time() if wall is None else wall) - self.wall)


@dataclass
class Target:
    id: int
    label: str
    confidence: float
    north: float
    east: float
    hits: int
    thumbnail: bytes
    reported: float          # wall time the last report arrived
    stamp: float = 0.0       # simulation time of the last sighting (from the message)
    clock: object = None     # SimClock of the link

    def age(self, now=None):
        """Seconds since the target was last seen."""
        if self.clock is not None and self.clock.now(now) is not None:
            return max(0.0, self.clock.now(now) - self.stamp)
        return (time.time() if now is None else now) - self.reported


@dataclass
class CommandRecord:
    message: MissionCommand
    text: str                # what the operator asked, in words
    sent: float              # wall time of the first send
    last_send: float
    retransmits: int = 0
    acks: list = field(default_factory=list)   # (status name, latency ms, reason, wall time)

    @property
    def id(self):
        return self.message.id

    @property
    def name(self):
        return COMMAND_NAMES.get(self.message.type, str(self.message.type))

    def first(self, status):
        for ack in self.acks:
            if ack[0] == status:
                return ack
        return None

    @property
    def accepted_ms(self):
        ack = self.first("ACCEPTED")
        return ack[1] if ack else None

    @property
    def done_ms(self):
        ack = self.first("DONE")
        return ack[1] if ack else None

    @property
    def state(self):
        """sent, accepted, done, rejected, failed or lost."""
        for status in ("REJECTED", "FAILED", "DONE", "ACCEPTED"):
            if self.first(status):
                return status.lower()
        return "lost" if time.time() - self.sent > NO_ANSWER_SECONDS else "sent"

    @property
    def note(self):
        for ack in reversed(self.acks):
            if ack[2]:
                return ack[2]
        return ""


def polygon_points(marker):
    return [(p.x, p.y) for p in marker.points]


class CameraFeed:
    """One camera view: subscribes on start(), keeps the newest picture (shrunk to CAMERA_MAX_WIDTH)."""

    def __init__(self, node, topic):
        self.node, self.topic = node, topic
        self.subscription = None
        self.latest = None                  # (width, height, rgb8 bytes, wall time of arrival)
        self.times = collections.deque(maxlen=30)

    def start(self):
        if self.subscription is None:
            self.subscription = self.node.create_subscription(Image, self.topic, self._on_image,
                                                              QoSProfile(depth=2))

    def _on_image(self, msg):
        if msg.encoding != "rgb8" or msg.width == 0:
            return
        picture = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        if msg.width > CAMERA_MAX_WIDTH:
            height = round(msg.height * CAMERA_MAX_WIDTH / msg.width)
            picture = cv2.resize(picture, (CAMERA_MAX_WIDTH, height), interpolation=cv2.INTER_AREA)
        now = time.time()
        self.latest = (picture.shape[1], picture.shape[0], picture.tobytes(), now)
        self.times.append(now)

    def frame(self):
        """The newest picture, or None if there is none yet or it is stale."""
        if self.latest is not None and time.time() - self.latest[3] < STALE_SECONDS:
            return self.latest
        return None

    def rate(self):
        """Pictures per second over the last few seconds."""
        recent = [t for t in self.times if time.time() - t < 4.0]
        return (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) >= 2 and recent[-1] > recent[0] else 0.0


class GroundLink(Node):
    def __init__(self, log_dir="", retransmit_s=1.0, max_retransmits=2):
        super().__init__("ground_station")
        self.retransmit_s = retransmit_s
        self.max_retransmits = max_retransmits
        self.status = None
        self.status_wall = 0.0
        self.clock = SimClock()
        self.targets = {}
        self.commands = {}
        self.order = []                 # command ids, oldest first
        self._sequence = 0
        # picture of the flight
        self.plane = None               # (north, east, up)
        self.plane_heading = None       # rad, 0 = north, clockwise
        self.trail = []
        self.path = []
        self.waypoint = None
        self.predicted = []
        self.footprint = []
        self.footprint_wall = 0.0
        self.view_centre = None
        # the two camera views perception draws for RViz; subscribed only after enable_cameras(), because
        # perception draws a view only while somebody listens (scripts without a window leave them off)
        self.cameras = {mode: CameraFeed(self, topic) for mode, topic in CAMERA_TOPICS.items()}
        self.follow = {"circle": [], "line": [], "ball": None, "text": "", "colour": (0.1, 0.9, 0.2),
                       "wall": 0.0}

        latched = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(MissionStatus, "/aksa/mission_status", self._on_status, latched)
        self.create_subscription(Detection, "/aksa/detections", self._on_detection, latched)
        self.create_subscription(CommandAck, "/aksa/command_ack", self._on_ack, QoSProfile(depth=50))
        self.create_subscription(MarkerArray, "/coverage_path_markers", self._on_path_markers, 5)
        self.create_subscription(MarkerArray, "/aksa/perception/markers", self._on_view_markers, 5)
        self.create_subscription(MarkerArray, "/aksa/follow_markers", self._on_follow_markers, 5)
        self.command_pub = self.create_publisher(MissionCommand, "/aksa/command", QoSProfile(depth=50))

        log_dir = log_dir or os.path.expanduser("~/.ros/aksa_ground_station")
        os.makedirs(log_dir, exist_ok=True)
        self.log_path = os.path.join(log_dir, time.strftime("commands_%Y%m%d_%H%M%S.csv"))
        self._log_file = open(self.log_path, "w", newline="")
        self._log = csv.writer(self._log_file)
        self._log.writerow(["wall_time", "command_id", "command", "request", "event", "latency_ms", "note"])
        self._log_file.flush()

    # --- what is shown ------------------------------------------------------------------------
    @property
    def connected(self):
        return self.status is not None and time.time() - self.status_wall < ALIVE_SECONDS

    def _on_status(self, msg):
        self.status, self.status_wall = msg, time.time()

    def _on_detection(self, msg):
        if msg.label == "other":        # perception withdrew it
            self.targets.pop(msg.id, None)
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.clock.update(stamp)
        self.targets[msg.id] = Target(
            msg.id, msg.label, float(msg.confidence), float(msg.north), float(msg.east), int(msg.hits),
            bytes(msg.thumbnail.data), time.time(), stamp, self.clock)

    def _on_path_markers(self, msg):
        for m in msg.markers:
            if m.ns == "coverage_path":
                self.path = polygon_points(m)
            elif m.ns == "active_waypoint":
                self.waypoint = (m.pose.position.x, m.pose.position.y)
            elif m.ns == "predicted_path":
                self.predicted = polygon_points(m) if m.action == Marker.ADD else []
            elif m.ns == "aksa_drone":
                self._set_plane(m.pose.position.x, m.pose.position.y, m.pose.position.z)

    def _set_plane(self, north, east, up):
        if self.trail:
            dn, de = north - self.trail[-1][0], east - self.trail[-1][1]
            if math.hypot(dn, de) < 1.0:
                self.plane = (north, east, up)
                return
            heading = math.atan2(de, dn)
            if self.plane_heading is None:
                self.plane_heading = heading
            else:   # smooth over the angle wrap
                self.plane_heading += math.atan2(math.sin(heading - self.plane_heading),
                                                 math.cos(heading - self.plane_heading)) * 0.5
        self.trail.append((north, east))
        del self.trail[:-TRAIL_POINTS]
        self.plane = (north, east, up)

    def _on_view_markers(self, msg):
        for m in msg.markers:
            if m.ns == "view" and m.id == 0:
                self.footprint, self.footprint_wall = polygon_points(m), time.time()
            elif m.ns == "view" and m.id == 1:
                self.view_centre = (m.pose.position.x, m.pose.position.y)

    def _on_follow_markers(self, msg):
        for m in msg.markers:
            if m.action == Marker.DELETEALL:
                self.follow.update(circle=[], line=[], ball=None, text="", wall=0.0)
            elif m.ns == "follow":
                self.follow["wall"] = time.time()
                self.follow["colour"] = (m.color.r, m.color.g, m.color.b)
                if m.id == 0:
                    self.follow["circle"] = polygon_points(m)
                elif m.id == 1:
                    self.follow["line"] = polygon_points(m)
                elif m.id == 2:
                    self.follow["ball"] = (m.pose.position.x, m.pose.position.y)
                elif m.id == 3:
                    self.follow["text"] = m.text

    # --- camera -------------------------------------------------------------------------------
    def enable_cameras(self):
        for feed in self.cameras.values():
            feed.start()

    def camera_frame(self, mode):
        return self.cameras[mode].frame()

    def camera_rate(self, mode):
        return self.cameras[mode].rate()

    def footprint_now(self):
        return self.footprint if time.time() - self.footprint_wall < STALE_SECONDS else []

    def follow_now(self):
        return self.follow if time.time() - self.follow["wall"] < STALE_SECONDS else None

    def sorted_targets(self, max_age=None):
        """Targets, most recently seen first; with max_age only those seen within that many seconds."""
        found = [t for t in self.targets.values() if max_age is None or t.age() <= max_age]
        return sorted(found, key=lambda t: t.age())

    # --- commands -----------------------------------------------------------------------------
    def _next_id(self):
        self._sequence += 1
        return (int(time.time()) % 4_000_000) * 1000 + self._sequence % 1000

    def _send(self, kind, text, target=0, apply=MissionCommand.APPLY_NOW, polygon=()):
        message = MissionCommand()
        message.id, message.type, message.target_id, message.apply = self._next_id(), kind, int(target), apply
        message.polygon = [Point(x=float(n), y=float(e), z=0.0) for n, e in polygon]
        message.stamp = self.get_clock().now().to_msg()
        now = time.time()
        record = CommandRecord(message, text, now, now)
        self.commands[message.id] = record
        self.order.append(message.id)
        self.command_pub.publish(message)
        self._write(record, "sent")
        return record

    def send_follow(self, target_id):
        target = self.targets.get(target_id)
        what = f"{target.label} #{target_id}" if target else f"target #{target_id}"
        return self._send(MissionCommand.FOLLOW, f"follow {what}", target=target_id)

    def send_continue(self):
        return self._send(MissionCommand.CONTINUE_SEARCH, "continue the search")

    def send_return(self):
        return self._send(MissionCommand.RETURN_HOME, "return home")

    def send_area(self, polygon, after_pass=False):
        """polygon: [(north, east), ...]; an empty list goes back to the default rectangle."""
        apply = MissionCommand.APPLY_AFTER_PASS if after_pass else MissionCommand.APPLY_NOW
        words = "default area" if not polygon else f"new area, {len(polygon)} vertices"
        return self._send(MissionCommand.SET_AREA, words + (", after this pass" if after_pass else ""),
                          apply=apply, polygon=polygon)

    def tick(self):
        """Call regularly: send unanswered commands again."""
        now = time.time()
        for record in self.commands.values():
            if (not record.acks and record.retransmits < self.max_retransmits
                    and now - record.last_send >= self.retransmit_s):
                record.retransmits += 1
                record.last_send = now
                self.command_pub.publish(record.message)
                self._write(record, "sent again")

    def _on_ack(self, msg):
        record = self.commands.get(msg.command_id)
        if record is None:
            return          # an answer to somebody else's command
        latency = (Time.from_msg(msg.ack_stamp) - Time.from_msg(msg.command_stamp)).nanoseconds * 1e-6
        ack = (ACK_NAMES.get(msg.status, str(msg.status)), latency, msg.reason, time.time())
        if any(a[0] == ack[0] for a in record.acks):
            return          # the answer to a repeated copy
        record.acks.append(ack)
        self._write(record, ack[0], latency, msg.reason)

    def _write(self, record, event, latency="", note=""):
        self._log.writerow([f"{time.time():.3f}", record.id, record.name, record.text, event,
                            "" if latency == "" else f"{latency:.2f}", note])
        self._log_file.flush()

    def recent_commands(self, count=50):
        return [self.commands[i] for i in self.order[-count:]][::-1]

    def summary(self):
        """Per command type: sent, successful (ACCEPTED, and DONE where the command has one) and times."""
        rows = {}
        for record in self.commands.values():
            rows.setdefault(record.name, []).append(record)
        out = {}
        for name, records in rows.items():
            accepted = [r.accepted_ms for r in records if r.accepted_ms is not None]
            done = [r.done_ms for r in records if r.done_ms is not None]
            out[name] = dict(
                sent=len(records),
                ok=sum(r.state in ("accepted", "done") for r in records),
                rejected=sum(r.state == "rejected" for r in records),
                lost=sum(r.state == "lost" for r in records),
                accepted_median_ms=statistics.median(accepted) if accepted else None,
                done_median_ms=statistics.median(done) if done else None)
        return out

    def destroy_node(self):
        self._log_file.close()
        super().destroy_node()
