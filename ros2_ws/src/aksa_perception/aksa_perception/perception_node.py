"""
Find people and animals in the camera frames and report where they are.

thermal hot regions -> RGB crop -> YOLO classifier -> ground position -> tracks -> /aksa/detections

Images carry simulation time. PX4 messages carry ROS time, so their stamps are converted with
sim = timestamp_sample + TimesyncStatus.estimated_offset. If that offset jumps (the simulation
stalled or ran slow) the node drops its pose history and waits until the offset settles, so that
frames are never placed with a wrong pose.

Publishes
  /aksa/detections              aksa_interfaces/Detection, reliable and kept for late joiners.
                                People and animals only; "other" is sent once, to withdraw an
                                id that was reported before
  /aksa/perception/rgb_view     RGB frame with a box round each detected person and animal
  /aksa/perception/thermal_view false-colour thermal frame with the hot spots outlined
Both views show the processed frames (5 Hz) and are only drawn while subscribed.
"""
import array
import collections
import math
import os

from aksa_bringup.terrain import Terrain
from aksa_interfaces.msg import Detection
from aksa_perception import geometry, views
from aksa_perception.candidates import find_candidates, rgb_crop
from aksa_perception.classifier import YoloClassifier
from aksa_perception.tracker import Tracker
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration, Time
from geometry_msgs.msg import Point
import cv2
import message_filters
import numpy as np
from px4_msgs.msg import TimesyncStatus, VehicleAttitude, VehicleLocalPosition
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from visualization_msgs.msg import Marker, MarkerArray

THUMBNAIL_SIZE = 128


class PerceptionNode(Node):

    def __init__(self):
        super().__init__('perception_node')
        terrain = os.path.join(get_package_share_directory('aksa_bringup'),
                               'worlds', 'aksa_forest.terrain.json')
        model = os.path.join(get_package_share_directory('aksa_perception'), 'models')

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.terrain = Terrain.load(param('terrain', terrain))
        self.threshold_k = param('threshold_k', 300.0)
        self.min_pixels = param('min_pixels', 4)
        self.target_height = param('target_height_m', 0.7)
        self.period = 1.0 / param('rate_hz', 5.0)
        # PX4's position runs this far ahead of the truth in simulation (GPS delay compensation)
        self.position_lead = param('position_lead_s', 0.104)
        self.origin_up = param('origin_up_m', 0.0)
        self.sync_tolerance_us = param('sync_tolerance_ms', 20.0) * 1000.0
        self.report_period = param('report_period_s', 2.0)
        self.closing_delay = param('closing_delay_s', 1.0)
        self.classifier = YoloClassifier(param('model_dir', model))
        self.tracker_args = {'gate': param('gate_m', 4.0), 'min_hits': param('min_hits', 5),
                             'memory': param('track_memory_s', 60.0),
                             'decide': self.classifier.decide,
                             'max_reach': param('retake_reach_m', 25.0),
                             'max_gap': param('retake_max_gap_s', 20.0),
                             'max_speeds': {'human': param('retake_human_mps', 1.5),
                                            'animal': param('retake_animal_mps', 3.5)}}

        self.attitude = geometry.PoseBuffer(quaternion=True)
        self.position = geometry.PoseBuffer()
        # camera gimbal joint angles (roll, pitch), stamped with simulation time by gimbal_controller
        self.use_gimbal = param('use_gimbal', True)
        self.gimbal = geometry.PoseBuffer()
        self.pending = collections.deque(maxlen=5)
        self.offset_us = None
        self.synced = False
        self.reset_tracking()

        latched = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.detection_pub = self.create_publisher(Detection, '/aksa/detections', latched)
        self.rgb_view_pub = self.create_publisher(Image, '/aksa/perception/rgb_view', 2)
        self.thermal_view_pub = self.create_publisher(
            Image, '/aksa/perception/thermal_view', 2)

        self.marker_pub = self.create_publisher(MarkerArray, '/aksa/perception/markers', 2)
        if self.use_gimbal:
            self.create_subscription(JointState, '/aksa/gimbal/joint_state', self.on_gimbal,
                                     QoSProfile(depth=100))
        self.create_subscription(TimesyncStatus, '/fmu/out/timesync_status', self.on_timesync,
                                 qos_profile_sensor_data)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude', self.on_attitude,
                                 qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_position, qos_profile_sensor_data)
        images = [
            message_filters.Subscriber(self, Image, topic, qos_profile=QoSProfile(depth=3))
            for topic in ('/aksa/rgb/image_raw', '/aksa/thermal/image_raw')]
        self.images = message_filters.TimeSynchronizer(images, 5)
        self.images.registerCallback(self.on_images)
        self.create_timer(10.0, self.report_status)
        self.get_logger().info('Waiting for images, PX4 pose and time sync')

    def reset_tracking(self):
        self.tracker = Tracker(**self.tracker_args)
        self.reported = {}      # track id -> label of its last message
        self.last_frame = None
        self.processed = 0
        self.unplaced = 0

    # --- pose ---------------------------------------------------------------------------------
    def on_timesync(self, msg):
        offset = msg.estimated_offset
        if offset == 0:       # not estimated yet
            return
        if self.offset_us is not None and abs(offset - self.offset_us) > self.sync_tolerance_us:
            self.get_logger().warn(
                f'Time sync moved by {(offset - self.offset_us) / 1000.0:.0f} ms; '
                'dropping pose history', throttle_duration_sec=5.0)
            self.synced = False
            self.attitude.clear()
            self.position.clear()
            self.pending.clear()
        else:
            self.synced = True
        self.offset_us = offset

    def on_attitude(self, msg):
        if self.synced:
            self.attitude.add((msg.timestamp_sample + self.offset_us) * 1e-6, msg.q)
            self.process_pending()

    def on_gimbal(self, msg):
        if len(msg.position) >= 2:
            self.gimbal.add(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                            (msg.position[0], msg.position[1]))
            self.process_pending()

    def on_position(self, msg):
        if self.synced and msg.xy_valid and msg.z_valid:
            self.position.add((msg.timestamp_sample + self.offset_us) * 1e-6,
                              (msg.x, msg.y, msg.z))
            self.process_pending()

    # --- images -------------------------------------------------------------------------------
    def on_images(self, rgb, thermal):
        stamp = rgb.header.stamp.sec + rgb.header.stamp.nanosec * 1e-9
        if self.last_frame is not None:
            if stamp < self.last_frame - 5.0:
                self.get_logger().warn('Simulation time went backwards; starting over')
                self.attitude.clear()
                self.position.clear()
                self.gimbal.clear()
                self.pending.clear()
                self.reset_tracking()
            elif stamp - self.last_frame < self.period - 1e-3:
                return
        self.last_frame = stamp
        self.pending.append((stamp, rgb, thermal))
        self.process_pending()

    def process_pending(self):
        while self.pending and self.attitude.newest is not None \
                and self.position.newest is not None:
            stamp = self.pending[0][0]
            # position_lead: the sample stamped (t - lead) describes where the plane is at t
            position_time = stamp - self.position_lead
            if self.attitude.newest < stamp or self.position.newest < position_time:
                return
            if self.use_gimbal and (self.gimbal.newest is None or self.gimbal.newest < stamp):
                return
            _, rgb, thermal = self.pending.popleft()
            attitude = self.attitude.at(stamp)
            position = self.position.at(position_time)
            gimbal = self.gimbal.at(stamp) if self.use_gimbal else (0.0, 0.0)
            if attitude is None or position is None or gimbal is None:
                self.unplaced += 1
                continue
            self.process(stamp, rgb, thermal, position, attitude, gimbal)

    def process(self, stamp, rgb_msg, thermal_msg, position, attitude, gimbal=(0.0, 0.0)):
        thermal = np.frombuffer(thermal_msg.data, np.uint16).reshape(
            thermal_msg.height, thermal_msg.width)
        rgb = np.frombuffer(rgb_msg.data, np.uint8).reshape(rgb_msg.height, rgb_msg.width, 3)
        camera, rotation = geometry.camera_pose_from_px4(position, attitude, self.origin_up, gimbal)
        found = find_candidates(
            thermal, camera, rotation, self.terrain.height, threshold_k=self.threshold_k,
            min_pixels=self.min_pixels, target_height=self.target_height)
        pictures = [rgb_crop(rgb, thermal.shape[1], c.box)[0] for c in found]
        sightings = [
            (c, evidence, cv2.resize(picture, (THUMBNAIL_SIZE, THUMBNAIL_SIZE)))
            for c, evidence, picture in zip(found, self.classifier.observe(pictures), pictures)]
        retaken = self.tracker.retaken
        tracks = self.tracker.update(stamp, sightings)
        if self.tracker.retaken != retaken:
            self.get_logger().info('A new track was recognised as an earlier target and took its id back '
                                   f'(ids taken back so far: {self.tracker.retaken})')
        self.processed += 1
        for track in self.tracker.due_reports(stamp, self.report_period, self.closing_delay):
            self.publish(track)
        self.publish_views(rgb_msg, thermal_msg, rgb, thermal, found, tracks)
        self.publish_markers(stamp, camera, rotation, thermal.shape[1], thermal.shape[0])

    # --- output -------------------------------------------------------------------------------
    def publish(self, track):
        label, confidence = self.classifier.decide(track.evidence)
        previous = self.reported.get(track.id)
        if label == 'other' and previous in (None, 'other'):
            return
        msg = Detection()
        seconds, nanoseconds = divmod(round(track.last_seen * 1e9), 1_000_000_000)
        msg.header.stamp = Time(sec=seconds, nanosec=nanoseconds)
        msg.header.frame_id = 'ned'
        msg.id = track.id
        msg.label, msg.confidence = label, confidence
        msg.north, msg.east, msg.hits = track.north, track.east, track.hits
        msg.thumbnail.header = msg.header
        msg.thumbnail.format = 'jpeg'
        ok, jpeg = cv2.imencode('.jpg', track.thumbnail[..., ::-1])
        if ok:
            msg.thumbnail.data = array.array('B', jpeg.tobytes())
        if label != previous:
            self.get_logger().info(
                f'Target {track.id}: {msg.label} ({msg.confidence:.2f}) at '
                f'north {msg.north:.1f}, east {msg.east:.1f}'
                + (f', was {previous}' if previous else ''))
        self.reported[track.id] = label
        self.detection_pub.publish(msg)

    def publish_views(self, rgb_msg, thermal_msg, rgb, thermal, found, tracks):
        """Publish the annotated pictures for RViz, each only while somebody watches it."""
        wanted_rgb = self.rgb_view_pub.get_subscription_count() > 0
        wanted_thermal = self.thermal_view_pub.get_subscription_count() > 0
        if not (wanted_rgb or wanted_thermal):
            return
        marks = [views.Mark(c.box, t.id, *self.classifier.decide(t.evidence), t.confirmed)
                 for c, t in zip(found, tracks)]
        if wanted_rgb:
            self.publish_image(self.rgb_view_pub, rgb_msg.header,
                               views.rgb_view(rgb, marks, thermal.shape[1]))
        if wanted_thermal:
            self.publish_image(self.thermal_view_pub, thermal_msg.header,
                               views.thermal_view(thermal, self.threshold_k, marks))

    def publish_markers(self, stamp, camera, rotation, width, height):
        """RViz (frame odom: x north, y east, z up): where the thermal camera looks and every
        confirmed person/animal track with its id. Only drawn while somebody subscribes."""
        if self.marker_pub.get_subscription_count() == 0:
            return
        now = self.get_clock().now().to_msg()
        life = Duration(sec=1)

        def marker(ns, mid, kind):
            m = Marker()
            m.header.frame_id, m.header.stamp = 'odom', now
            m.ns, m.id, m.type, m.action, m.lifetime = ns, mid, kind, Marker.ADD, life
            return m

        def ground(u, v):
            hit = geometry.intersect_terrain(
                camera, geometry.pixel_ray(u, v, width, height, rotation), self.terrain.height,
                max_off_nadir=math.radians(80))
            # ENU -> odom (north, east, up)
            return None if hit is None else Point(x=float(hit[0][1]), y=float(hit[0][0]),
                                                  z=float(hit[0][2]))
        out = []
        corners = [ground(u, v) for u, v in ((0, 0), (width, 0), (width, height), (0, height))]
        if all(c is not None for c in corners):
            outline = marker('view', 0, Marker.LINE_STRIP)
            outline.scale.x = 1.0
            outline.color.r, outline.color.g, outline.color.b, outline.color.a = 0.2, 0.9, 1.0, 0.9
            outline.points = corners + [corners[0]]
            out.append(outline)
        centre = ground(width / 2.0, height / 2.0)
        if centre is not None:
            cross = marker('view', 1, Marker.SPHERE)
            cross.pose.position = centre
            cross.scale.x = cross.scale.y = cross.scale.z = 3.0
            cross.color.r, cross.color.g, cross.color.b, cross.color.a = 0.2, 0.9, 1.0, 0.9
            out.append(cross)
        for t in self.tracker.tracks:
            if not t.confirmed:
                continue
            label, _ = self.classifier.decide(t.evidence)
            if label == 'other':
                continue
            seen_ago = stamp - t.last_seen
            colour = (1.0, 0.25, 0.25) if label == 'human' else (1.0, 0.8, 0.1)
            z = self.terrain.height(t.east, t.north)
            dot = marker('track', t.id * 2, Marker.CYLINDER)
            dot.pose.position = Point(x=float(t.north), y=float(t.east), z=float(z) + 0.5)
            dot.scale.x = dot.scale.y = 5.0
            dot.scale.z = 1.0
            dot.color.r, dot.color.g, dot.color.b = colour
            dot.color.a = 0.9 if seen_ago < 1.0 else 0.4   # faded = in memory, not in view
            text = marker('track', t.id * 2 + 1, Marker.TEXT_VIEW_FACING)
            text.pose.position = Point(x=float(t.north), y=float(t.east), z=float(z) + 6.0)
            text.scale.z = 5.0
            text.color.r = text.color.g = text.color.b = 1.0
            text.color.a = 1.0 if seen_ago < 1.0 else 0.5
            text.text = f'{label} #{t.id}' + ('' if seen_ago < 1.0 else f' ({seen_ago:.0f}s)')
            out += [dot, text]
        self.marker_pub.publish(MarkerArray(markers=out))

    @staticmethod
    def publish_image(publisher, header, picture):
        msg = Image()
        msg.header = header
        msg.height, msg.width = picture.shape[:2]
        msg.encoding, msg.step = 'rgb8', picture.shape[1] * 3
        msg.data = array.array('B', picture.tobytes())    # bytes would be far slower
        publisher.publish(msg)

    def report_status(self):
        labels = [self.classifier.decide(t.evidence)[0]
                  for t in self.tracker.tracks if t.confirmed]
        if self.processed == 0:
            self.get_logger().warn(
                f'No frame processed yet (time sync {"ok" if self.synced else "missing"}, '
                f'pose {"ok" if self.attitude.newest else "missing"}, '
                f'images {"ok" if self.last_frame else "missing"})')
        else:
            self.get_logger().info(
                f'{self.processed} frames processed, {self.unplaced} without a pose, '
                f'in memory: {labels.count("human")} people, {labels.count("animal")} '
                f'animals, {labels.count("other")} other')


def main():
    rclpy.init()
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
