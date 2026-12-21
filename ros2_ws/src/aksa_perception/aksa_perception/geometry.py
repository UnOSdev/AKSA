"""
Camera geometry: where on the ground a pixel looks.

World coordinates are Gazebo ENU metres (x east, y north, z up), the frame of the terrain
height file. PX4 local coordinates are NED with the origin at the spawn point, which is the
world origin: north = world y, east = world x.

A camera pose is (position, rotation), where the columns of the 3x3 rotation are the camera's
forward (optical axis), left and image-up directions in the world frame, as in Gazebo.
"""
import bisect
import collections
import math

import numpy as np

HFOV = 1.396  # rad, both cameras (rc_cessna/model.sdf)
CAMERA_IN_BODY = np.array([0.05, 0.0, 0.30])  # camera_link in the PX4 body frame (FRD), m
# camera forward, left, up expressed in the body frame: looking down, image top = plane nose
CAMERA_AXES_IN_BODY = np.array([[0.0, 0.0, 1.0], [0.0, -1.0, 0.0], [1.0, 0.0, 0.0]])
ENU_FROM_NED = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])


def focal_length(width, hfov=HFOV):
    """Focal length in pixels of a pinhole camera with square pixels."""
    return width / 2.0 / math.tan(hfov / 2.0)


def quaternion_matrix(q):
    """Rotation matrix of a (w, x, y, z) quaternion."""
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def gimbal_matrix(roll, pitch):
    """Rotation of the camera gimbal in the body frame FRD.

    roll and pitch are the joint angles of the plane model (gimbal_roll_joint about the nose axis,
    gimbal_pitch_joint about the LEFT axis, both in Gazebo's FLU body frame, radians). The roll joint
    is outside: orientation = Rx(roll) @ Ry(pitch). In FRD the left axis is -y, so the pitch
    rotation turns into Ry(-pitch) and the roll rotation stays Rx(roll). Both zero = fixed nadir camera.
    """
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(-pitch), math.sin(-pitch)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return rx @ ry


def camera_pose_from_px4(position_ned, attitude, origin_up=0.0, gimbal=(0.0, 0.0)):
    """Camera pose from the PX4 local position and attitude quaternion (NED from body FRD).

    gimbal = (roll, pitch) joint angles of the camera gimbal, see gimbal_matrix.
    """
    body = quaternion_matrix(attitude)
    position = ENU_FROM_NED @ (np.asarray(position_ned, float) + body @ CAMERA_IN_BODY)
    position[2] += origin_up
    return position, ENU_FROM_NED @ body @ gimbal_matrix(*gimbal) @ CAMERA_AXES_IN_BODY


def pixel_ray(u, v, width, height, rotation):
    """Return the unit direction in the world of the ray through pixel (u, v)."""
    f = focal_length(width)
    ray = rotation @ np.array([1.0, -(u - width / 2.0) / f, -(v - height / 2.0) / f])
    return ray / np.linalg.norm(ray)


def project(point, position, rotation, width, height):
    """Pixel (u, v) at which a world point appears, or None if it is behind the camera."""
    p = rotation.T @ (np.asarray(point, float) - position)
    if p[0] <= 0.1:
        return None
    f = focal_length(width)
    return width / 2.0 - f * p[1] / p[0], height / 2.0 - f * p[2] / p[0]


def intersect_terrain(position, ray, terrain_height, above=0.0, max_off_nadir=math.radians(55)):
    """
    Point where a ray reaches the surface `above` metres over the terrain.

    terrain_height(x, y) gives the ground height. Returns (point, distance), or None if the ray
    is more than max_off_nadir away from straight down or the camera is not above the surface.
    """
    if ray[2] > -math.cos(max_off_nadir):
        return None
    level = terrain_height(position[0], position[1]) + above
    point, distance = position, 0.0
    # The ground is gentle compared with the steep rays accepted here, so this converges fast.
    for _ in range(8):
        distance = (position[2] - level) / -ray[2]
        if distance <= 0:
            return None
        point = position + distance * ray
        level = terrain_height(point[0], point[1]) + above
    return point, float(distance)


class PoseBuffer:
    """Timed samples of a vector (or unit quaternion), linearly interpolated."""

    def __init__(self, size=200, quaternion=False):
        self.times = collections.deque(maxlen=size)
        self.values = collections.deque(maxlen=size)
        self.quaternion = quaternion

    def add(self, t, value):
        if self.times and t <= self.times[-1]:
            return
        value = np.asarray(value, float)
        if self.quaternion and self.values and np.dot(value, self.values[-1]) < 0:
            value = -value
        self.times.append(t)
        self.values.append(value)

    def clear(self):
        self.times.clear()
        self.values.clear()

    @property
    def newest(self):
        return self.times[-1] if self.times else None

    def at(self, t, max_gap=0.2):
        """Value at time t, or None if t is outside the samples or they are too far apart."""
        i = bisect.bisect_left(self.times, t)
        if i < len(self.times) and self.times[i] == t:
            return self.values[i]
        if i == 0 or i == len(self.times):
            return None
        t0, t1 = self.times[i - 1], self.times[i]
        if t1 - t0 > max_gap:
            return None
        a = (t - t0) / (t1 - t0)
        value = (1 - a) * self.values[i - 1] + a * self.values[i]
        return value / np.linalg.norm(value) if self.quaternion else value
