#!/usr/bin/env python3
"""mission_manager: the coverage planner plus a state machine, operator commands with acknowledgements,
a status topic and a log file. See MISSION_MANAGER_DESIGN.md.

States: PREFLIGHT (until armed in Offboard) -> SEARCH <-> FOLLOW / RETURN.
FOLLOW circles the reported position of one target (a Detection id from perception) at `follow_radius`; the
centre of the circle moves with the target's estimated velocity, and the camera gimbal is told to look at the
target (/aksa/gimbal/look_at). The plane's speed cannot be commanded in Offboard with this PX4 (see
MISSION_MANAGER_DESIGN.md), so it circles at its trim airspeed.
Commands (/aksa/command, aksa_interfaces/MissionCommand) are answered on /aksa/command_ack:
ACCEPTED or REJECTED at once, then DONE (or FAILED) when the effect is real. The time from the sender's
command stamp to the ack stamp is the response time; every command and ack is also a row of the CSV log
`mission_log_<time>.csv` in the parameter `log_dir`, with that time.
"""
import csv
import math
import os
import time

import rclpy
from aksa_interfaces.msg import CommandAck, Detection, MissionCommand, MissionStatus
from geometry_msgs.msg import Point, PointStamped
from px4_msgs.msg import VehicleStatus
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from aksa_core.coverage_planner_node import CoveragePlanner
from aksa_core.follow import TargetTracker, orbit_aim_point, orbit_direction
from aksa_core.polygon_coverage import validate_polygon

PREFLIGHT = "PREFLIGHT"
SEARCH = "SEARCH"
RETURN = "RETURN"
FOLLOW = "FOLLOW"

HOME = (0.0, 0.0)  # the spawn point, NED
HOME_ARRIVED = 40.0  # m, how far inside the circle (home_radius + this) counts as "circling home"
COMMAND_NAMES = {
    MissionCommand.FOLLOW: "FOLLOW",
    MissionCommand.CONTINUE_SEARCH: "CONTINUE_SEARCH",
    MissionCommand.RETURN_HOME: "RETURN_HOME",
    MissionCommand.SET_AREA: "SET_AREA",
}
STATUS_NAMES = {CommandAck.ACCEPTED: "ACCEPTED", CommandAck.REJECTED: "REJECTED",
                CommandAck.DONE: "DONE", CommandAck.FAILED: "FAILED"}
REMEMBERED_COMMANDS = 100


class MissionManager(CoveragePlanner):
    def __init__(self):
        super().__init__("mission_manager")
        self.declare_parameter("log_dir", "")  # empty = ~/.ros/aksa_mission
        self.declare_parameter("home_radius", 80.0)  # m, circle flown for RETURN_HOME
        self.declare_parameter("follow_radius", 28.0)  # m, circle flown around a followed target (tested 2026-12-02)
        # no report for follow_reacquire_s: the target walked out of the gimbal's view, so the plane flies a
        # wide circle with the camera at nadir (footprint 67 m wide) until it is reported again
        self.declare_parameter("follow_reacquire_s", 15.0)
        self.declare_parameter("follow_reacquire_radius", 60.0)
        self.declare_parameter("follow_lead", 40.0)  # m, how far ahead on the circle the plane aims
        self.declare_parameter("follow_lost_s", 30.0)  # s without a report: status says the target is lost
        self.state = PREFLIGHT
        self.pending_area = None  # (command, polygon or None for the default rectangle)
        self.return_command = None
        self.targets = {}  # Detection id -> (label, TargetTracker), people and animals reported so far
        self.follow_id = None
        self.follow_command = None
        self.follow_direction = 1
        self.follow_lost_logged = False
        self.look_at_clear = 0  # NaN look-at messages still to send after leaving FOLLOW
        self.answers = {}  # command id -> acks sent, to answer a repeated command the same way
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.status_pub = self.create_publisher(MissionStatus, "/aksa/mission_status", latched)
        self.ack_pub = self.create_publisher(CommandAck, "/aksa/command_ack", QoSProfile(depth=50))
        self.create_subscription(MissionCommand, "/aksa/command", self.on_command, QoSProfile(depth=50))
        self.create_timer(0.5, self.publish_status)
        self.look_at_pub = self.create_publisher(PointStamped, "/aksa/gimbal/look_at", 10)
        self.create_timer(0.2, self.publish_look_at)
        self.follow_marker_pub = self.create_publisher(MarkerArray, "/aksa/follow_markers", 10)
        self.create_timer(0.2, self.publish_follow_markers)
        self.follow_markers_shown = False
        self.create_subscription(
            Detection, "/aksa/detections", self.on_detection,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

        log_dir = self.get_parameter("log_dir").value or os.path.expanduser("~/.ros/aksa_mission")
        os.makedirs(log_dir, exist_ok=True)
        self.log_path = os.path.join(log_dir, time.strftime("mission_log_%Y%m%d_%H%M%S.csv"))
        self.log_file = open(self.log_path, "w", newline="")
        self.log_writer = csv.writer(self.log_file)
        self.log_writer.writerow(["wall_time", "event", "details", "response_time_s"])
        self.log_event("start", f"state={self.state}")
        self.get_logger().info(f"Mission log: {self.log_path}")
        self.logged_pass = 0
        self.create_timer(0.2, self.update_state)

    # --- log and acknowledgements -------------------------------------------------------------
    def log_event(self, event, details="", response_time=None):
        self.log_writer.writerow([f"{time.time():.3f}", event, details,
                                  "" if response_time is None else f"{response_time:.4f}"])
        self.log_file.flush()

    def ack(self, command, status, reason=""):
        msg = CommandAck()
        msg.command_id, msg.command_type, msg.command_stamp = command.id, command.type, command.stamp
        msg.ack_stamp = self.get_clock().now().to_msg()
        msg.status, msg.reason = status, reason
        self.ack_pub.publish(msg)
        latency = (Time.from_msg(msg.ack_stamp) - Time.from_msg(command.stamp)).nanoseconds * 1e-9
        self.log_event("ack", f"id={command.id} {COMMAND_NAMES.get(command.type, command.type)} "
                              f"{STATUS_NAMES[status]} {reason}".strip(), latency)
        self.answers.setdefault(command.id, []).append(msg)
        if status in (CommandAck.REJECTED, CommandAck.ACCEPTED):
            self.get_logger().info(
                f"Command {command.id} {COMMAND_NAMES.get(command.type, command.type)}: "
                f"{STATUS_NAMES[status]} {reason}".strip())
        return msg

    # --- commands ------------------------------------------------------------------------------
    def on_command(self, command):
        name = COMMAND_NAMES.get(command.type, f"type {command.type}")
        if command.id in self.answers:  # sent again: repeat the answers, do nothing twice
            for old in self.answers[command.id]:
                self.ack_pub.publish(old)
            return
        self.log_event("command", f"id={command.id} {name} apply={command.apply} "
                                  f"target={command.target_id} vertices={len(command.polygon)}")
        while len(self.answers) >= REMEMBERED_COMMANDS:
            self.answers.pop(next(iter(self.answers)))
        self.answers[command.id] = []
        handler = {
            MissionCommand.FOLLOW: self.cmd_follow,
            MissionCommand.CONTINUE_SEARCH: self.cmd_continue_search,
            MissionCommand.RETURN_HOME: self.cmd_return_home,
            MissionCommand.SET_AREA: self.cmd_set_area,
        }.get(command.type)
        if handler is None:
            self.ack(command, CommandAck.REJECTED, f"unknown command type {command.type}")
            return
        try:
            handler(command)
        except Exception as error:  # a bad command must not take the plane's node down
            self.get_logger().error(f"Command {command.id} failed: {error!r}")
            self.ack(command, CommandAck.REJECTED, f"internal error: {error}")

    def plane_course(self):
        speed = math.hypot(*self.velocity)
        return math.atan2(self.velocity[1], self.velocity[0]) if speed > 3.0 else None

    def on_detection(self, msg):
        if msg.label == "other":  # withdrawn: perception decided it was not a person or animal
            if msg.id != self.follow_id:  # a target being followed stays, at its last position
                self.targets.pop(msg.id, None)
            return
        entry = self.targets.setdefault(msg.id, (msg.label, TargetTracker()))
        entry[1].add(time.time(), float(msg.north), float(msg.east))

    def target_estimate(self):
        """(north, east) of the followed target now, or None."""
        if self.follow_id is None or self.follow_id not in self.targets:
            return None
        return self.targets[self.follow_id][1].position(time.time())

    def cmd_follow(self, command):
        if self.state == PREFLIGHT:
            self.ack(command, CommandAck.REJECTED, "the plane is not flying yet")
            return
        if command.target_id not in self.targets:
            self.ack(command, CommandAck.REJECTED, f"unknown target id {command.target_id}")
            return
        self.ack(command, CommandAck.ACCEPTED)
        if self.state == FOLLOW and self.follow_command is not None:
            self.ack(self.follow_command, CommandAck.FAILED, f"switched to target {command.target_id}")
        previous = self.state
        self.follow_id, self.follow_command, self.follow_lost_logged = command.target_id, command, False
        self.state = FOLLOW
        centre = self.target_estimate()
        self.follow_direction = orbit_direction((self.current_x, self.current_y), centre, self.velocity)
        self.return_command = None
        self.log_event("state", f"{previous} -> FOLLOW target={command.target_id}")

    def leave_follow(self):
        self.follow_id, self.follow_command = None, None
        self.look_at_clear = 5

    def reacquiring(self):
        """True while the followed target has not been reported for follow_reacquire_s."""
        entry = self.targets.get(self.follow_id)
        return (self.state == FOLLOW and entry is not None
                and entry[1].age(time.time()) > self.get_parameter("follow_reacquire_s").value)

    def follow_radius_now(self):
        return self.get_parameter(
            "follow_reacquire_radius" if self.reacquiring() else "follow_radius").value

    def publish_look_at(self):
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        if self.state == FOLLOW:
            centre = self.target_estimate()
            if centre is None:
                return
            if self.reacquiring():
                msg.point.x = msg.point.y = float("nan")  # nadir: widest view of the ground around the circle
            else:
                msg.point.x, msg.point.y = float(centre[0]), float(centre[1])
        elif self.look_at_clear > 0:
            self.look_at_clear -= 1
            msg.point.x = msg.point.y = float("nan")
        else:
            return
        self.look_at_pub.publish(msg)

    def publish_follow_markers(self):
        """RViz: while following, the orbit circle, a line from the plane to the target, the estimated
        target and a caption. Green = target reported recently, orange = re-acquiring (target not seen)."""
        centre = self.target_estimate() if self.state == FOLLOW else None
        if centre is None:
            if self.follow_markers_shown:  # clear once
                clear = Marker()
                clear.action = Marker.DELETEALL
                self.follow_marker_pub.publish(MarkerArray(markers=[clear]))
                self.follow_markers_shown = False
            return
        self.follow_markers_shown = True
        now = self.get_clock().now().to_msg()
        reacquiring = self.reacquiring()
        colour = (1.0, 0.55, 0.0) if reacquiring else (0.1, 0.9, 0.2)
        tracker = self.targets[self.follow_id][1]

        def marker(mid, kind):
            m = Marker()
            m.header.frame_id, m.header.stamp = "odom", now
            m.ns, m.id, m.type, m.action = "follow", mid, kind, Marker.ADD
            m.color.r, m.color.g, m.color.b, m.color.a = (*colour, 0.9)
            return m

        circle = marker(0, Marker.LINE_STRIP)
        circle.scale.x = 1.5
        radius = self.follow_radius_now()
        for k in range(73):
            a = 2 * math.pi * k / 72
            circle.points.append(Point(x=float(centre[0] + radius * math.cos(a)),
                                       y=float(centre[1] + radius * math.sin(a)),
                                       z=float(-self.search_altitude)))
        line = marker(1, Marker.LINE_LIST)  # lock-on line plane -> target on the ground
        line.scale.x = 0.8
        line.points = [Point(x=float(self.current_x), y=float(self.current_y), z=float(-self.current_z)),
                       Point(x=float(centre[0]), y=float(centre[1]), z=0.0)]
        ball = marker(2, Marker.SPHERE)
        ball.pose.position = Point(x=float(centre[0]), y=float(centre[1]), z=1.0)
        ball.scale.x = ball.scale.y = ball.scale.z = 6.0
        text = marker(3, Marker.TEXT_VIEW_FACING)
        text.pose.position = Point(x=float(centre[0]), y=float(centre[1]), z=14.0)
        text.scale.z = 7.0
        text.color.r = text.color.g = text.color.b = 1.0
        text.text = (f"FOLLOW id {self.follow_id}  {tracker.speed():.1f} m/s  "
                     f"last seen {min(tracker.age(time.time()), 999):.0f} s ago"
                     + ("  RE-ACQUIRING" if reacquiring else ""))
        self.follow_marker_pub.publish(MarkerArray(markers=[circle, line, ball, text]))

    def setpoint_target(self):
        if self.state == FOLLOW:
            centre = self.target_estimate()
            if centre is not None:
                aim = orbit_aim_point((self.current_x, self.current_y), centre,
                                      self.follow_radius_now(), self.follow_direction,
                                      self.get_parameter("follow_lead").value)
                return aim[0], aim[1], self.search_altitude
        return super().setpoint_target()

    def advance_waypoints(self):
        return self.state != FOLLOW

    def cmd_continue_search(self, command):
        if self.state not in (RETURN, FOLLOW):
            self.ack(command, CommandAck.ACCEPTED)
            self.ack(command, CommandAck.DONE, "already searching" if self.state == SEARCH
                     else "will search as soon as the plane is flying")
            return
        self.ack(command, CommandAck.ACCEPTED)
        if self.state == FOLLOW:
            if self.follow_command is not None:  # never got to "circling": the command is over now
                self.ack(self.follow_command, CommandAck.FAILED, "ended by CONTINUE_SEARCH")
            self.leave_follow()
        previous = self.state
        self.return_command = None
        self.state = SEARCH
        start, course = (self.current_x, self.current_y), self.plane_course()
        queued, self.pending_area = self.pending_area, None
        if queued is not None:
            self.apply_area(queued[1], start, course)
            self.ack(queued[0], CommandAck.DONE, "applied when the search resumed")
        else:
            self.waypoints = self.build_path(start, course)
            self.current_wp_idx = 0
        self.log_event("state", f"{previous} -> SEARCH")
        self.ack(command, CommandAck.DONE, "searching again")

    def cmd_return_home(self, command):
        if self.state == PREFLIGHT:
            self.ack(command, CommandAck.REJECTED, "the plane is not flying yet")
            return
        self.ack(command, CommandAck.ACCEPTED)
        if self.state == RETURN:
            self.ack(command, CommandAck.DONE, "already returning")
            return
        if self.state == FOLLOW:
            if self.follow_command is not None:
                self.ack(self.follow_command, CommandAck.FAILED, "ended by RETURN_HOME")
            self.leave_follow()
        previous = self.state
        self.state = RETURN
        self.waypoints = self.home_circle()
        self.current_wp_idx = 0
        self.return_command = command
        self.log_event("state", f"{previous} -> RETURN")

    def home_circle(self):
        """Waypoints of a circle around home, starting at the point the plane reaches most easily."""
        radius = self.get_parameter("home_radius").value
        n = 8
        points = [(HOME[0] + radius * math.cos(2 * math.pi * k / n),
                   HOME[1] + radius * math.sin(2 * math.pi * k / n)) for k in range(n)]
        start = min(range(n), key=lambda k: math.hypot(points[k][0] - self.current_x,
                                                       points[k][1] - self.current_y))
        step = 1
        vx, vy = self.velocity
        if math.hypot(vx, vy) > 3.0:  # the way round that agrees with the plane's heading
            a = 2 * math.pi * start / n
            tangent = (-math.sin(a), math.cos(a))  # increasing angle
            step = 1 if tangent[0] * vx + tangent[1] * vy >= 0 else -1
        return [(*points[(start + step * k) % n], self.search_altitude) for k in range(n)]

    def cmd_set_area(self, command):
        polygon = [(float(p.x), float(p.y)) for p in command.polygon]
        if polygon:
            error = validate_polygon(polygon)
            if error:
                self.ack(command, CommandAck.REJECTED, error)
                return
            if len(polygon) > 60:
                self.ack(command, CommandAck.REJECTED, "too many vertices (at most 60)")
                return
        else:
            polygon = None  # the default rectangle
        if command.apply not in (MissionCommand.APPLY_NOW, MissionCommand.APPLY_AFTER_PASS):
            self.ack(command, CommandAck.REJECTED, f"unknown apply mode {command.apply}")
            return
        if self.state == PREFLIGHT or (self.state == SEARCH and command.apply == MissionCommand.APPLY_NOW):
            try:
                self.apply_area(polygon, (self.current_x, self.current_y), self.plane_course())
            except ValueError as error:
                self.ack(command, CommandAck.REJECTED, str(error))
                return
            self.ack(command, CommandAck.ACCEPTED)
            self.ack(command, CommandAck.DONE, "new area is the active plan")
            return
        # queued: after the pass (SEARCH) or when the search resumes (RETURN)
        try:
            self.check_plannable(polygon)
        except ValueError as error:
            self.ack(command, CommandAck.REJECTED, str(error))
            return
        if self.pending_area is not None:
            self.ack(self.pending_area[0], CommandAck.FAILED,
                     f"replaced by the newer queued area of command {command.id}")
        self.pending_area = (command, polygon)
        self.ack(command, CommandAck.ACCEPTED, "queued")
        self.log_event("queue", f"area of command {command.id}")

    def check_plannable(self, polygon):
        """Raise ValueError if no path can be planned for this polygon (None = default rectangle)."""
        if polygon is not None:
            self.build_path_for(polygon, (self.current_x, self.current_y), None)

    def build_path_for(self, polygon, start, course):
        old = self.polygon
        self.polygon = polygon
        try:
            return self.build_path(start, course)
        finally:
            self.polygon = old

    def apply_area(self, polygon, start, course):
        """Make polygon (None = default rectangle) the search area and plan its first pass."""
        if polygon is None:
            self.clear_area_callback(None, None)
        else:
            self.set_polygon(polygon, start, course)

    def start_next_pass(self):
        if self.state == RETURN:  # keep circling
            self.current_wp_idx = 0
            return
        if self.pending_area is not None:  # the queued area takes over at the end of the pass
            command, polygon = self.pending_area
            self.pending_area = None
            corner = self.waypoints[-1]
            self.apply_area(polygon, (corner[0], corner[1]), self.plane_course())
            self.ack(command, CommandAck.DONE, "applied at the end of the pass")
            return
        super().start_next_pass()

    # --- state ---------------------------------------------------------------------------------
    def update_state(self):
        flying = (
            self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            and self.arming_state == VehicleStatus.ARMING_STATE_ARMED
        )
        if self.state == PREFLIGHT and flying:
            self.log_event("state", "PREFLIGHT -> SEARCH")
            self.get_logger().info("State PREFLIGHT -> SEARCH")
            self.state = SEARCH
        if self.state == SEARCH and self.pass_number != self.logged_pass:
            self.logged_pass = self.pass_number
            self.log_event(
                "pass",
                f"{self.pass_number} lanes_along_x={self.lanes_along_x} "
                f"waypoints={len(self.waypoints)} predicted_outside={self.current_predicted_outside():.1f}",
            )
        if self.state == FOLLOW and self.follow_id in self.targets:
            tracker = self.targets[self.follow_id][1]
            centre = tracker.position(time.time())
            radius = self.get_parameter("follow_radius").value
            if self.follow_command is not None and math.hypot(
                    self.current_x - centre[0], self.current_y - centre[1]) < radius + 25.0:
                command, self.follow_command = self.follow_command, None
                self.ack(command, CommandAck.DONE, "circling the target")
            lost = tracker.age(time.time()) > self.get_parameter("follow_lost_s").value
            if lost and not self.follow_lost_logged:
                self.follow_lost_logged = True
                self.log_event("follow_lost", f"target={self.follow_id} age={tracker.age(time.time()):.0f}s")
                self.get_logger().warning(f"Target {self.follow_id} not reported for a while; circling its last position")
            elif not lost:
                self.follow_lost_logged = False
        if self.state == RETURN and self.return_command is not None:
            radius = self.get_parameter("home_radius").value
            if math.hypot(self.current_x - HOME[0], self.current_y - HOME[1]) < radius + HOME_ARRIVED:
                command, self.return_command = self.return_command, None
                self.ack(command, CommandAck.DONE, "circling home")

    def current_predicted_outside(self):
        return self.last_predicted_outside if self.polygon else 0.0

    def area_corners(self):
        if self.polygon:
            return list(self.polygon)
        b = self.search_boundary
        return [(b["x_min"], b["y_min"]), (b["x_max"], b["y_min"]),
                (b["x_max"], b["y_max"]), (b["x_min"], b["y_max"])]

    def publish_status(self):
        msg = MissionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = self.state
        msg.pass_number = self.pass_number
        msg.waypoint_index = self.current_wp_idx
        msg.waypoint_count = len(self.waypoints)
        msg.area_queued = self.pending_area is not None
        msg.polygon = [Point(x=float(x), y=float(y), z=0.0) for x, y in self.area_corners()]
        msg.predicted_outside = float(self.current_predicted_outside())
        msg.warnings = list(self.last_warnings) if self.polygon else []
        nan = float("nan")
        msg.target_north = msg.target_east = nan
        if self.follow_id is not None and self.follow_id in self.targets:
            tracker = self.targets[self.follow_id][1]
            msg.follow_target = self.follow_id
            centre = tracker.position(time.time())
            msg.target_north, msg.target_east = float(centre[0]), float(centre[1])
            msg.target_speed = float(tracker.speed())
            msg.target_age = float(tracker.age(time.time()))
        self.status_pub.publish(msg)

    def destroy_node(self):
        self.log_event("stop", f"state={self.state}")
        self.log_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
