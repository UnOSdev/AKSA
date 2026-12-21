#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
    QoSDurabilityPolicy,
)

from px4_msgs.msg import OffboardControlMode
from px4_msgs.msg import TrajectorySetpoint
from px4_msgs.msg import VehicleCommand
from px4_msgs.msg import VehicleLocalPosition
from px4_msgs.msg import VehicleStatus
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, PointStamped
from std_srvs.srv import Empty

from aksa_core.path_prediction import predict_path
from aksa_core.polygon_coverage import plan_polygon, validate_polygon

CRUISE_SPEED = 15.0  # m/s, used for the predicted path until the plane is up to speed

# Messages to PX4 carry timestamp 0, which makes PX4 stamp them with its own clock on arrival.
# A ROS time would be converted with the XRCE time sync estimate. After simulation stalls that
# estimate was seconds off, PX4 saw fresh Offboard commands as old, and started a failsafe.
PX4_STAMP_ON_ARRIVAL = 0

CLOSE_DISTANCE = 25.0  # m, a click this close to the first vertex closes the drawn polygon
MAX_VERTICES = 60


def lawnmower_path(boundary, lane_spacing, altitude, start, lanes_along_x):
    """Return the (x, y, z) waypoints of one lawnmower pass over the boundary.

    The pass begins at the boundary corner nearest to start = (x, y). Lanes run along x
    (north-south) if lanes_along_x is true, otherwise along y (east-west).
    """
    x_range = (boundary["x_min"], boundary["x_max"])
    y_range = (boundary["y_min"], boundary["y_max"])
    start_x, start_y = start
    # Order each range so that it begins at the starting corner
    if abs(start_x - x_range[1]) < abs(start_x - x_range[0]):
        x_range = x_range[::-1]
    if abs(start_y - y_range[1]) < abs(start_y - y_range[0]):
        y_range = y_range[::-1]

    # "along" is the axis a lane runs on, "across" the axis that steps from lane to lane
    along, across = (x_range, y_range) if lanes_along_x else (y_range, x_range)
    width = abs(across[1] - across[0])
    step_sign = 1.0 if across[1] > across[0] else -1.0
    num_lanes = int(math.ceil(width / lane_spacing))

    waypoints = []
    for i in range(num_lanes + 1):
        lane = across[0] + step_sign * min(i * lane_spacing, width)
        ends = along if i % 2 == 0 else along[::-1]
        for end in ends:
            x, y = (end, lane) if lanes_along_x else (lane, end)
            waypoints.append((x, y, altitude))
    return waypoints


class CoveragePlanner(Node):
    def __init__(self, name="coverage_planner"):
        super().__init__(name)

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Publishers
        self.offboard_control_mode_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", 10
        )
        self.trajectory_setpoint_pub = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10
        )
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", 10
        )
        self.marker_pub = self.create_publisher(
            MarkerArray, "/coverage_path_markers", 10
        )

        # Subscribers
        self.local_position_sub = self.create_subscription(
            VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1",
            self.local_position_callback,
            qos_profile,
        )
        self.vehicle_status_sub = self.create_subscription(
            VehicleStatus,
            "/fmu/out/vehicle_status_v4",
            self.vehicle_status_callback,
            qos_profile,
        )

        # Telemetry & State variables
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_z = 0.0
        self.velocity = (0.0, 0.0)  # north, east
        self.acceleration = (0.0, 0.0)  # north, east, smoothed
        self.heading = 0.0
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        self.offboard_setpoint_counter = 0
        self.offboard_command_sent = False

        # Search area: the rectangle below, or a polygon (parameter `area`, RViz clicks)
        self.declare_parameter("area", "")  # "x,y;x,y;..." in NED metres, empty = rectangle
        self.declare_parameter("end_margin", 10.0)  # m kept between the path and the polygon edge
        self.declare_parameter("corner_clearance", 15.0)  # m around reflex corners
        self.polygon = None
        self.last_warnings = []  # about the corners of the current polygon, for the ground station
        self.last_predicted_outside = 0.0  # m, worst overshoot the flight simulation expects
        self.draft = []  # vertices clicked so far

        # Shift search area forward along North axis so the plane flies into it after takeoff
        self.search_boundary = {
            "x_min": 100.0,  # Start 100m ahead of spawn
            "x_max": 400.0,  # Extend to 400m North
            "y_min": -150.0,  # 150m West
            "y_max": 150.0,  # 150m East
        }
        self.search_altitude = -40.0  # 40 meters altitude (NED Z is negative up)
        self.lane_spacing = 60.0  # Wider lanes for smooth Cessna turning radius
        self.acceptance_radius = 35.0  # Generous waypoint acceptance radius

        # The first pass starts at (x_min, y_min) with north-south lanes. The launch file spawns
        # the plane facing this corner.
        self.pass_number = 1
        self.lanes_along_x = True
        self.waypoints = lawnmower_path(
            self.search_boundary,
            self.lane_spacing,
            self.search_altitude,
            (self.search_boundary["x_min"], self.search_boundary["y_min"]),
            self.lanes_along_x,
        )
        self.current_wp_idx = 0

        self.create_subscription(PointStamped, "/clicked_point", self.clicked_point_callback, 10)
        self.create_service(Empty, "~/clear_area", self.clear_area_callback)
        area = self.get_parameter("area").value
        if area:
            try:
                self.set_polygon(
                    [tuple(float(c) for c in v.split(",")) for v in area.split(";") if v.strip()],
                    (self.search_boundary["x_min"], self.search_boundary["y_min"]),
                )
            except ValueError as error:
                self.get_logger().error(f"Ignoring parameter area: {error}")

        self.timer = self.create_timer(0.05, self.timer_callback)
        self.marker_timer = self.create_timer(0.2, self.publish_visualization_markers)

        self.get_logger().info(
            f"Coverage Planner Initialized with {len(self.waypoints)} waypoints."
        )

    def build_path(self, start, course=None):
        """Waypoints of one pass over the current search area, beginning near start.

        course (radians from north through east) is the heading the plane has at start, if known.
        """
        if self.polygon is None:
            return lawnmower_path(
                self.search_boundary,
                self.lane_spacing,
                self.search_altitude,
                start,
                self.lanes_along_x,
            )
        plan = plan_polygon(
            self.polygon,
            self.lane_spacing,
            self.search_altitude,
            start,
            self.lanes_along_x,
            course=course,
            end_margin=self.get_parameter("end_margin").value,
            clearance=self.get_parameter("corner_clearance").value,
        )
        self.get_logger().info(
            f"Polygon pass: {len(plan.waypoints)} waypoints, simulated flight leaves the area by "
            f"at most {plan.predicted_outside:.1f} m ({plan.changes} waypoints pulled back)"
        )
        for warning in plan.warnings:
            self.get_logger().warning(f"Search area: {warning}")
        self.last_warnings = plan.warnings
        self.last_predicted_outside = plan.predicted_outside
        return plan.waypoints

    def set_polygon(self, polygon, start, course=None):
        """Search this polygon from now on (raises ValueError if it cannot be searched)."""
        error = validate_polygon(polygon)
        if error:
            raise ValueError(error)
        old = (self.polygon, self.pass_number, self.lanes_along_x, self.waypoints, self.current_wp_idx)
        self.polygon, self.pass_number, self.lanes_along_x = polygon, 1, True
        try:
            self.waypoints = self.build_path(start, course)
        except ValueError:
            self.polygon, self.pass_number, self.lanes_along_x = old[0], old[1], old[2]
            raise
        self.current_wp_idx = 0
        self.get_logger().info(
            f"Search area is a polygon of {len(polygon)} vertices; "
            f"{len(self.waypoints)} waypoints in pass 1"
        )

    def clicked_point_callback(self, msg: PointStamped):
        """RViz 'Publish Point': each click adds a vertex; a click near the first one closes."""
        point = (float(msg.point.x), float(msg.point.y))  # the RViz frame is NED: x north, y east
        if len(self.draft) >= 3 and math.hypot(point[0] - self.draft[0][0],
                                               point[1] - self.draft[0][1]) < CLOSE_DISTANCE:
            polygon, self.draft = self.draft, []
            try:
                self.set_polygon(polygon, (self.current_x, self.current_y))
            except ValueError as error:
                self.get_logger().error(f"Polygon rejected: {error}. Draw it again.")
            return
        if len(self.draft) >= MAX_VERTICES:
            self.get_logger().error("Too many vertices, the polygon was dropped")
            self.draft = []
            return
        self.draft.append(point)
        self.get_logger().info(
            f"Vertex {len(self.draft)} at ({point[0]:.0f}, {point[1]:.0f}); click near the first "
            f"vertex to close the shape"
        )

    def clear_area_callback(self, request, response):
        """Back to the default rectangle (and forget a polygon that is being drawn)."""
        self.draft = []
        self.polygon, self.pass_number, self.lanes_along_x = None, 1, True
        self.waypoints = self.build_path((self.current_x, self.current_y))
        self.current_wp_idx = 0
        self.get_logger().info("Search area reset to the default rectangle")
        return response

    def start_next_pass(self):
        """Search the area again with the lanes turned 90 degrees, from the corner just reached."""
        corner_x, corner_y, _ = self.waypoints[-1]
        self.pass_number += 1
        self.lanes_along_x = not self.lanes_along_x
        speed = math.hypot(*self.velocity)
        course = math.atan2(self.velocity[1], self.velocity[0]) if speed > 3.0 else None
        self.waypoints = self.build_path((corner_x, corner_y), course)
        # Waypoint 0 is the corner the plane has just reached
        self.current_wp_idx = 1
        direction = "north-south" if self.lanes_along_x else "east-west"
        self.get_logger().info(
            f"Starting search pass {self.pass_number} with {direction} lanes"
        )

    def local_position_callback(self, msg: VehicleLocalPosition):
        self.current_x = msg.x
        self.current_y = msg.y
        self.current_z = msg.z
        self.velocity = (msg.vx, msg.vy)
        # Light smoothing: the raw acceleration is too noisy to read the current turn from
        self.acceleration = tuple(
            old + 0.2 * (new - old) for old, new in zip(self.acceleration, (msg.ax, msg.ay))
        )
        self.heading = msg.heading

    def vehicle_status_callback(self, msg: VehicleStatus):
        if msg.nav_state != self.nav_state:
            self.get_logger().info(
                f"nav_state {self.nav_state} -> {msg.nav_state}, failsafe={msg.failsafe}"
            )
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state

    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.timestamp = PX4_STAMP_ON_ARRIVAL
        msg.position = True
        self.offboard_control_mode_pub.publish(msg)

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.timestamp = PX4_STAMP_ON_ARRIVAL
        msg.param1 = param1
        msg.param2 = param2
        msg.command = command
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)

    def predicted_path_marker(self):
        """The curve the plane is expected to fly through the rest of this pass (orange)."""
        marker = Marker()
        marker.header.frame_id = "odom"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "predicted_path"
        marker.id = 3
        # The prediction only holds while this planner is steering
        if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            marker.action = Marker.DELETE
            return marker

        speed = math.hypot(*self.velocity)
        if speed > 0.5 * CRUISE_SPEED:
            course = math.atan2(self.velocity[1], self.velocity[0])
            # Sideways acceleration, positive to the right: how hard the plane is turning now
            turn = -self.acceleration[0] * math.sin(course) + self.acceleration[1] * math.cos(course)
        else:  # still on the take-off roll
            course, turn, speed = self.heading, 0.0, CRUISE_SPEED
        path = predict_path(
            (self.current_x, self.current_y, self.current_z),
            course,
            speed,
            turn,
            self.waypoints[self.current_wp_idx:],
            self.acceptance_radius,
        )

        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 2.5
        marker.color.r = 1.0
        marker.color.g = 0.45
        marker.color.b = 0.0
        marker.color.a = 1.0
        for x, y, z in path:
            marker.points.append(Point(x=x, y=y, z=-z))
        if len(marker.points) < 2:
            marker.action = Marker.DELETE
        return marker

    def area_markers(self, frame_id):
        if self.polygon is not None:
            outline = self.polygon
        else:
            b = self.search_boundary
            outline = [(b["x_min"], b["y_min"]), (b["x_max"], b["y_min"]),
                       (b["x_max"], b["y_max"]), (b["x_min"], b["y_max"])]
        area = Marker()
        area.header.frame_id = frame_id
        area.header.stamp = self.get_clock().now().to_msg()
        area.ns, area.id, area.type, area.action = "search_area", 10, Marker.LINE_STRIP, Marker.ADD
        area.scale.x = 2.0
        area.color.g, area.color.a = 1.0, 0.9
        area.points = [Point(x=x, y=y, z=0.5) for x, y in outline + outline[:1]]

        draft = Marker()
        draft.header.frame_id = frame_id
        draft.header.stamp = area.header.stamp
        draft.ns, draft.id, draft.type = "draft_area", 11, Marker.LINE_STRIP
        vertices = Marker()
        vertices.header.frame_id = frame_id
        vertices.header.stamp = area.header.stamp
        vertices.ns, vertices.id, vertices.type = "draft_area", 12, Marker.SPHERE_LIST
        if self.draft:
            draft.action = vertices.action = Marker.ADD
            draft.scale.x = 2.0
            draft.color.r, draft.color.g, draft.color.a = 1.0, 0.6, 1.0
            draft.points = [Point(x=x, y=y, z=1.0) for x, y in self.draft]
            vertices.scale.x = vertices.scale.y = vertices.scale.z = 8.0
            vertices.color.r, vertices.color.g, vertices.color.a = 1.0, 0.6, 1.0
            vertices.points = list(draft.points)
        else:
            draft.action = vertices.action = Marker.DELETE
        return [area, draft, vertices]

    def publish_visualization_markers(self):
        marker_array = MarkerArray()
        frame_id = "odom"

        # 1. Path Line Strip
        path_marker = Marker()
        path_marker.header.frame_id = frame_id
        path_marker.header.stamp = self.get_clock().now().to_msg()
        path_marker.ns = "coverage_path"
        path_marker.id = 0
        path_marker.type = Marker.LINE_STRIP
        path_marker.action = Marker.ADD
        path_marker.scale.x = 2.0
        path_marker.color.r = 0.0
        path_marker.color.g = 0.5
        path_marker.color.b = 1.0
        path_marker.color.a = 0.8

        for wp in self.waypoints:
            p = Point()
            p.x = wp[0]
            p.y = wp[1]
            p.z = -wp[2]
            path_marker.points.append(p)
        marker_array.markers.append(path_marker)

        # 2. Active Target Waypoint (Yellow Sphere)
        if self.waypoints and self.current_wp_idx < len(self.waypoints):
            target_marker = Marker()
            target_marker.header.frame_id = frame_id
            target_marker.header.stamp = self.get_clock().now().to_msg()
            target_marker.ns = "active_waypoint"
            target_marker.id = 1
            target_marker.type = Marker.SPHERE
            target_marker.action = Marker.ADD

            target_wp = self.waypoints[self.current_wp_idx]
            target_marker.pose.position.x = target_wp[0]
            target_marker.pose.position.y = target_wp[1]
            target_marker.pose.position.z = -target_wp[2]

            target_marker.scale.x = 10.0
            target_marker.scale.y = 10.0
            target_marker.scale.z = 10.0
            target_marker.color.r = 1.0
            target_marker.color.g = 1.0
            target_marker.color.b = 0.0
            target_marker.color.a = 1.0
            marker_array.markers.append(target_marker)

        # 3. Drone Position (Red Sphere)
        drone_marker = Marker()
        drone_marker.header.frame_id = frame_id
        drone_marker.header.stamp = self.get_clock().now().to_msg()
        drone_marker.ns = "aksa_drone"
        drone_marker.id = 2
        drone_marker.type = Marker.SPHERE
        drone_marker.action = Marker.ADD
        drone_marker.pose.position.x = self.current_x
        drone_marker.pose.position.y = self.current_y
        drone_marker.pose.position.z = -self.current_z
        drone_marker.scale.x = 12.0
        drone_marker.scale.y = 12.0
        drone_marker.scale.z = 12.0
        drone_marker.color.r = 1.0
        drone_marker.color.g = 0.0
        drone_marker.color.b = 0.0
        drone_marker.color.a = 1.0
        marker_array.markers.append(drone_marker)

        # 4. Predicted flight path
        marker_array.markers.append(self.predicted_path_marker())

        # 5. Search area outline (green) and the polygon being drawn (orange)
        marker_array.markers.extend(self.area_markers(frame_id))

        self.marker_pub.publish(marker_array)

    def setpoint_target(self):
        """The (north, east, down) point sent to PX4 now. A subclass may fly something else."""
        return self.waypoints[self.current_wp_idx]

    def advance_waypoints(self):
        """False while a subclass flies its own setpoints (no waypoint is 'reached' then)."""
        return True

    def timer_callback(self):
        if self.nav_state == VehicleStatus.NAVIGATION_STATE_MAX:
            return

        self.publish_offboard_control_mode()

        if self.waypoints:
            target_wp = self.setpoint_target()
            nan = float("nan")
            sp_msg = TrajectorySetpoint()
            sp_msg.timestamp = PX4_STAMP_ON_ARRIVAL
            for i in range(3):
                sp_msg.position[i] = float(target_wp[i])
                sp_msg.velocity[i] = (
                    nan  # NaN = "do not control" (position-only waypoint mode)
                )
                sp_msg.acceleration[i] = nan
                sp_msg.jerk[i] = nan
            sp_msg.yaw = nan  # fixed-wing heading follows the path
            sp_msg.yawspeed = nan
            self.trajectory_setpoint_pub.publish(sp_msg)

        if self.offboard_setpoint_counter < 50:
            self.offboard_setpoint_counter += 1
        elif self.offboard_setpoint_counter == 50 and not self.offboard_command_sent:
            if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.publish_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0
                )
                self.offboard_command_sent = True

        if (
            self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            and self.arming_state == VehicleStatus.ARMING_STATE_DISARMED
        ):
            self.publish_vehicle_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0
            )

        if (
            self.waypoints
            and self.advance_waypoints()
            and self.arming_state == VehicleStatus.ARMING_STATE_ARMED
            and self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        ):
            target_wp = self.waypoints[self.current_wp_idx]
            dist_to_wp = math.sqrt(
                (self.current_x - target_wp[0]) ** 2
                + (self.current_y - target_wp[1]) ** 2
                + (self.current_z - target_wp[2]) ** 2
            )
            dxy = math.hypot(
                self.current_x - target_wp[0], self.current_y - target_wp[1]
            )
            self.get_logger().info(
                f"pos=({self.current_x:.0f}, {self.current_y:.0f}, {self.current_z:.0f}) "
                f"wp[{self.current_wp_idx}]=({target_wp[0]:.0f}, {target_wp[1]:.0f}, {target_wp[2]:.0f}) "
                f"dxy={dxy:.0f} dz={self.current_z - target_wp[2]:.0f} dist3d={dist_to_wp:.0f}",
                throttle_duration_sec=1.0,
            )

            if dist_to_wp < self.acceptance_radius:
                if self.current_wp_idx < len(self.waypoints) - 1:
                    self.current_wp_idx += 1
                    self.get_logger().info(
                        f"Reached WP. Advancing to index {self.current_wp_idx}"
                    )
                else:
                    self.start_next_pass()


def main(args=None):
    rclpy.init(args=args)
    node = CoveragePlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
