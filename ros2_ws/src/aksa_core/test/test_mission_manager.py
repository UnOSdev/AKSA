"""Offline test of the mission_manager's commands: a real node, no PX4, no simulator.

The node and a probe node exchange MissionCommand / CommandAck over DDS (ROS 2 must be sourced)."""
import math
import time

import pytest
import rclpy
from aksa_interfaces.msg import CommandAck, Detection, MissionCommand
from geometry_msgs.msg import Point
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile

from aksa_core.mission_manager_node import FOLLOW, PREFLIGHT, RETURN, SEARCH, MissionManager

SQUARE = [(150, -100), (350, -100), (350, 100), (150, 100)]
BOWTIE = [(100, -100), (300, 100), (300, -100), (100, 100)]


@pytest.fixture()
def rig(tmp_path):
    rclpy.init()
    node = MissionManager.__new__(MissionManager)
    # the node reads its log directory from a parameter: build it with one
    rclpy.utilities.try_shutdown()
    rclpy.init(args=["--ros-args", "-p", f"log_dir:={tmp_path}"])
    node = MissionManager()
    probe = rclpy.create_node("probe")
    acks = []
    probe.create_subscription(CommandAck, "/aksa/command_ack", acks.append, QoSProfile(depth=50))
    pub = probe.create_publisher(MissionCommand, "/aksa/command", QoSProfile(depth=50))
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)

    def send(type_, ident, polygon=(), apply=0, target=0, wait=0.6):
        cmd = MissionCommand()
        cmd.id, cmd.type, cmd.apply, cmd.target_id = ident, type_, apply, target
        cmd.polygon = [Point(x=float(x), y=float(y)) for x, y in polygon]
        cmd.stamp = probe.get_clock().now().to_msg()
        end = time.time() + 2.0
        while pub.get_subscription_count() == 0 and time.time() < end:
            executor.spin_once(timeout_sec=0.05)
        pub.publish(cmd)
        end = time.time() + wait
        while time.time() < end:
            executor.spin_once(timeout_sec=0.05)
        return [a.status for a in acks if a.command_id == ident]

    def spin(seconds=0.4):
        end = time.time() + seconds
        while time.time() < end:
            executor.spin_once(timeout_sec=0.05)

    send.spin = spin
    yield node, send, acks
    executor.shutdown()
    node.destroy_node()
    probe.destroy_node()
    rclpy.shutdown()


def test_preflight_answers(rig):
    node, send, _ = rig
    assert node.state == PREFLIGHT
    assert send(MissionCommand.FOLLOW, 1, target=3) == [CommandAck.REJECTED]  # not flying
    assert send(MissionCommand.RETURN_HOME, 2) == [CommandAck.REJECTED]
    assert send(MissionCommand.CONTINUE_SEARCH, 3) == [CommandAck.ACCEPTED, CommandAck.DONE]
    assert send(99, 4) == [CommandAck.REJECTED]


def test_set_area_validates_and_applies(rig):
    node, send, acks = rig
    assert send(MissionCommand.SET_AREA, 10, BOWTIE) == [CommandAck.REJECTED]
    assert node.polygon is None
    assert "cross" in [a.reason for a in acks if a.command_id == 10][0]
    assert send(MissionCommand.SET_AREA, 11, SQUARE) == [CommandAck.ACCEPTED, CommandAck.DONE]
    assert node.polygon == SQUARE
    assert send(MissionCommand.SET_AREA, 12, []) == [CommandAck.ACCEPTED, CommandAck.DONE]  # reset
    assert node.polygon is None
    assert send(MissionCommand.SET_AREA, 13, SQUARE, apply=7) == [CommandAck.REJECTED]


def test_repeated_command_is_answered_but_not_repeated(rig):
    node, send, acks = rig
    assert send(MissionCommand.SET_AREA, 20, SQUARE) == [CommandAck.ACCEPTED, CommandAck.DONE]
    node.polygon = None  # if the command ran again, the polygon would come back
    again = send(MissionCommand.SET_AREA, 20, SQUARE)
    assert node.polygon is None
    assert again[:2] == [CommandAck.ACCEPTED, CommandAck.DONE]


def test_queued_area_waits_for_the_end_of_the_pass(rig):
    node, send, acks = rig
    node.state = SEARCH
    node.waypoints = [(100.0, -150.0, -40.0), (400.0, 150.0, -40.0)]
    assert send(MissionCommand.SET_AREA, 30, SQUARE, apply=MissionCommand.APPLY_AFTER_PASS) == [
        CommandAck.ACCEPTED]
    assert node.polygon is None and node.pending_area is not None
    # a newer queued area replaces it: the first one fails
    other = [(150, -50), (350, -50), (350, 50), (150, 50)]
    send(MissionCommand.SET_AREA, 31, other, apply=MissionCommand.APPLY_AFTER_PASS)
    assert CommandAck.FAILED in [a.status for a in acks if a.command_id == 30]
    node.start_next_pass()  # what the planner calls when a pass ends
    send.spin()
    assert node.polygon == other and node.pending_area is None
    assert [a.status for a in acks if a.command_id == 31][-1] == CommandAck.DONE


def test_force_replans_at_once_in_search(rig):
    node, send, _ = rig
    node.state = SEARCH
    node.current_x, node.current_y = 120.0, 0.0
    assert send(MissionCommand.SET_AREA, 40, SQUARE, apply=MissionCommand.APPLY_NOW) == [
        CommandAck.ACCEPTED, CommandAck.DONE]
    assert node.polygon == SQUARE and node.current_wp_idx == 0


def test_return_home_and_continue(rig):
    node, send, acks = rig
    node.state = SEARCH
    node.current_x, node.current_y = 300.0, 100.0
    assert send(MissionCommand.RETURN_HOME, 50) == [CommandAck.ACCEPTED]
    assert node.state == RETURN and len(node.waypoints) == 8
    node.current_x, node.current_y = 60.0, 0.0  # inside the circle
    time.sleep(0.5)
    node.update_state()
    send.spin()
    assert [a.status for a in acks if a.command_id == 50] == [CommandAck.ACCEPTED, CommandAck.DONE]
    node.start_next_pass()  # keeps circling
    assert node.state == RETURN and node.current_wp_idx == 0
    # an area ordered while returning waits for CONTINUE_SEARCH
    assert send(MissionCommand.SET_AREA, 51, SQUARE) == [CommandAck.ACCEPTED]
    assert node.polygon is None
    assert send(MissionCommand.CONTINUE_SEARCH, 52) == [CommandAck.ACCEPTED, CommandAck.DONE]
    send.spin()
    assert node.state == SEARCH and node.polygon == SQUARE
    assert [a.status for a in acks if a.command_id == 51][-1] == CommandAck.DONE


def test_response_time_is_logged(rig):
    node, send, acks = rig
    send(MissionCommand.CONTINUE_SEARCH, 60)
    rows = open(node.log_path).read().splitlines()
    assert any("ack,id=60 CONTINUE_SEARCH ACCEPTED" in r for r in rows)
    latency = [r for r in rows if "ack,id=60" in r][0].split(",")[-1]
    assert 0.0 <= float(latency) < 0.5


def detection(node, ident, north, east, label="human"):
    msg = Detection()
    msg.id, msg.north, msg.east, msg.label = ident, north, east, label
    node.on_detection(msg)


def test_follow_rejects_unknown_targets_and_follows_known_ones(rig):
    node, send, acks = rig
    node.state = SEARCH
    node.current_x, node.current_y, node.velocity = 300.0, 100.0, (0.0, 14.0)
    assert send(MissionCommand.FOLLOW, 70, target=9) == [CommandAck.REJECTED]
    assert "unknown target id 9" in [a.reason for a in acks if a.command_id == 70][0]
    detection(node, 9, 200.0, 40.0)
    assert send(MissionCommand.FOLLOW, 71, target=9) == [CommandAck.ACCEPTED]
    assert node.state == FOLLOW and node.follow_id == 9
    # the plane aims at a point on the circle around the target, and no waypoint is advanced
    aim = node.setpoint_target()
    assert math.hypot(aim[0] - 200.0, aim[1] - 40.0) == pytest.approx(node.get_parameter("follow_radius").value, abs=1.0)
    assert aim[2] == node.search_altitude and not node.advance_waypoints()
    # the plane gets close: DONE
    node.current_x, node.current_y = 200.0 + 45.0, 40.0
    node.update_state()
    send.spin()
    assert [a.status for a in acks if a.command_id == 71] == [CommandAck.ACCEPTED, CommandAck.DONE]
    # a withdrawal of the followed target is ignored, of another one is not
    detection(node, 9, 0.0, 0.0, "other")
    assert 9 in node.targets
    detection(node, 4, 10.0, 10.0)
    detection(node, 4, 10.0, 10.0, "other")
    assert 4 not in node.targets


def test_follow_ends_with_continue_or_return(rig):
    node, send, acks = rig
    node.state = SEARCH
    node.current_x, node.current_y = 300.0, 100.0
    detection(node, 5, 250.0, -150.0)  # far from the plane: never "circling" in this test
    send(MissionCommand.FOLLOW, 80, target=5)
    assert node.state == FOLLOW
    assert send(MissionCommand.CONTINUE_SEARCH, 81) == [CommandAck.ACCEPTED, CommandAck.DONE]
    assert node.state == SEARCH and node.follow_id is None
    assert CommandAck.FAILED in [a.status for a in acks if a.command_id == 80]  # follow was ended
    send(MissionCommand.FOLLOW, 82, target=5)
    assert send(MissionCommand.RETURN_HOME, 83) == [CommandAck.ACCEPTED]
    assert node.state == RETURN and node.follow_id is None
    # a new area ordered during FOLLOW is queued and applied at CONTINUE_SEARCH
    send(MissionCommand.CONTINUE_SEARCH, 84)
    send(MissionCommand.FOLLOW, 85, target=5)
    assert send(MissionCommand.SET_AREA, 86, SQUARE) == [CommandAck.ACCEPTED]
    assert node.polygon is None
    send(MissionCommand.CONTINUE_SEARCH, 87)
    assert node.polygon == SQUARE


def test_follow_widens_the_circle_when_the_target_is_not_reported(rig):
    node, send, acks = rig
    node.state = SEARCH
    node.current_x, node.current_y = 300.0, 100.0
    detection(node, 5, 250.0, -150.0)
    send(MissionCommand.FOLLOW, 90, target=5)
    assert not node.reacquiring() and node.follow_radius_now() == node.get_parameter("follow_radius").value
    tracker = node.targets[5][1]
    tracker.samples[-1] = (time.time() - 20.0, 250.0, -150.0)  # last report 20 s ago (limit 15 s)
    assert node.reacquiring()
    assert node.follow_radius_now() == node.get_parameter("follow_reacquire_radius").value
    detection(node, 5, 250.0, -150.0)  # reported again: tight circle again
    assert not node.reacquiring()
