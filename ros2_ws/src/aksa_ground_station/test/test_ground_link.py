"""GroundLink against a real mission_manager (no PX4, no simulator; ROS 2 must be sourced)."""
import array
import csv
import time

import pytest
import rclpy
from aksa_core.mission_manager_node import MissionManager
from aksa_interfaces.msg import Detection, MissionCommand
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from aksa_ground_station.ground_link import GroundLink

SQUARE = [(150, -100), (350, -100), (350, 100), (150, 100)]
LATCHED = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def spin(executor, seconds):
    end = time.time() + seconds
    while time.time() < end:
        executor.spin_once(timeout_sec=0.02)


@pytest.fixture()
def rig(tmp_path):
    rclpy.init(args=["--ros-args", "-p", f"log_dir:={tmp_path}"])
    manager = MissionManager()
    link = GroundLink(log_dir=str(tmp_path), retransmit_s=0.3)
    probe = rclpy.create_node("probe")
    executor = SingleThreadedExecutor()
    for node in (manager, link, probe):
        executor.add_node(node)
    yield manager, link, probe, executor, tmp_path
    executor.shutdown()
    for node in (manager, link, probe):
        node.destroy_node()
    rclpy.shutdown()


def test_commands_are_answered_and_measured(rig):
    manager, link, probe, executor, tmp_path = rig
    spin(executor, 0.5)
    follow = link.send_follow(7)                # nothing known by that id, and the plane is not flying
    cont = link.send_continue()
    area = link.send_area(SQUARE)
    bad = link.send_area([(0, 0), (10, 0), (10, 10)])   # far too small
    spin(executor, 1.0)
    assert follow.state == "rejected" and "not flying" in follow.note
    assert cont.state == "done" and cont.accepted_ms is not None and cont.done_ms is not None
    assert 0 <= cont.accepted_ms < 500
    assert area.state == "done"
    assert bad.state == "rejected" and "under" in bad.note
    summary = link.summary()
    assert summary["CONTINUE_SEARCH"]["ok"] == 1 and summary["SET_AREA"]["rejected"] == 1
    assert [r.id for r in link.recent_commands(2)] == [bad.id, area.id]     # newest first
    rows = list(csv.reader(open(link.log_path)))
    assert rows[0][4] == "event" and any(r[4] == "DONE" for r in rows[1:])


def test_unanswered_command_is_sent_again_then_lost(rig):
    _, link, probe, executor, _ = rig
    seen = []
    probe.create_subscription(MissionCommand, "/aksa/command", seen.append, QoSProfile(depth=50))
    spin(executor, 0.3)
    link.command_pub = probe.create_publisher(MissionCommand, "/aksa/command_unheard", 10)   # nobody answers
    record = link.send_continue()
    for _ in range(30):
        link.tick()
        spin(executor, 0.05)
    assert record.retransmits == 2 and record.state in ("sent", "lost") and not record.acks


def test_duplicate_answers_are_ignored(rig):
    manager, link, probe, executor, _ = rig
    spin(executor, 0.3)
    record = link.send_continue()
    spin(executor, 0.5)
    link.command_pub.publish(record.message)    # a repeated copy: the manager answers again
    spin(executor, 0.5)
    assert [a[0] for a in record.acks] == ["ACCEPTED", "DONE"]


def test_targets_and_markers(rig):
    manager, link, probe, executor, _ = rig
    pub = probe.create_publisher(Detection, "/aksa/detections", LATCHED)
    spin(executor, 0.3)
    for ident, label in ((1, "human"), (2, "animal")):
        d = Detection()
        d.id, d.label, d.north, d.east, d.confidence = ident, label, 200.0 + ident, -30.0, 0.9
        pub.publish(d)
    spin(executor, 0.4)
    assert {t.id: t.label for t in link.targets.values()} == {1: "human", 2: "animal"}
    withdraw = Detection()
    withdraw.id, withdraw.label = 1, "other"
    pub.publish(withdraw)
    spin(executor, 0.3)
    assert list(link.targets) == [2]

    # the real manager publishes its path markers: the link must decode them into its waypoints
    spin(executor, 0.6)
    assert link.path == [(wp[0], wp[1]) for wp in manager.waypoints] and len(link.path) > 2

    def plane(x, y):
        m = Marker()
        m.ns, m.id, m.pose.position.x, m.pose.position.y, m.pose.position.z = "aksa_drone", 2, x, y, 40.0
        return MarkerArray(markers=[m])
    link.trail.clear()
    link._on_path_markers(plane(100.0, 0.0))
    link._on_path_markers(plane(100.0, 10.0))       # moved east: heading 90 degrees
    assert link.plane == (100.0, 10.0, 40.0)
    assert abs(link.plane_heading - 1.5708) < 0.01
    link._on_path_markers(plane(100.2, 10.0))       # under 1 m: no new heading
    assert abs(link.plane_heading - 1.5708) < 0.01


def test_age_of_replayed_detections_uses_their_stamps(rig):
    """Detections kept for late joiners arrive together: the old one must not look fresh."""
    manager, link, probe, executor, _ = rig
    pub = probe.create_publisher(Detection, "/aksa/detections", LATCHED)
    spin(executor, 0.3)
    for ident, sim_time in ((1, 50.0), (2, 100.0), (3, 98.0)):
        d = Detection()
        d.id, d.label, d.north, d.east = ident, "human", 200.0, 0.0
        d.header.stamp.sec, d.header.stamp.nanosec = int(sim_time), 0
        pub.publish(d)
    spin(executor, 0.5)
    ages = {t.id: t.age() for t in link.targets.values()}
    assert 49.5 < ages[1] < 52.0 and ages[2] < 2.0 and 1.5 < ages[3] < 4.0
    assert [t.id for t in link.sorted_targets()] == [2, 3, 1]
    assert [t.id for t in link.sorted_targets(max_age=10)] == [2, 3]


def picture(width, height, value=120):
    from sensor_msgs.msg import Image
    msg = Image()
    msg.width, msg.height, msg.encoding, msg.step = width, height, "rgb8", width * 3
    msg.data = array.array("B", bytes([value]) * (width * height * 3))
    return msg


def test_cameras_are_subscribed_only_when_enabled_and_big_pictures_shrink(rig):
    from sensor_msgs.msg import Image
    manager, link, probe, executor, _ = rig
    rgb = probe.create_publisher(Image, "/aksa/perception/rgb_view", 2)
    thermal = probe.create_publisher(Image, "/aksa/perception/thermal_view", 2)
    spin(executor, 0.3)
    assert rgb.get_subscription_count() == 0 and thermal.get_subscription_count() == 0   # scripts: nothing drawn
    link.enable_cameras()
    link.enable_cameras()                       # twice is harmless
    spin(executor, 0.5)
    assert rgb.get_subscription_count() == 1 and thermal.get_subscription_count() == 1
    rgb.publish(picture(1280, 960))
    thermal.publish(picture(640, 480, 200))
    thermal.publish(picture(640, 480, 200))
    spin(executor, 0.6)
    width, height, data, _ = link.camera_frame("rgb")
    assert (width, height) == (640, 480) and len(data) == 640 * 480 * 3 and data[0] == 120
    assert link.camera_frame("thermal")[:2] == (640, 480) and link.camera_frame("thermal")[2][0] == 200
    assert link.camera_rate("thermal") > 0
