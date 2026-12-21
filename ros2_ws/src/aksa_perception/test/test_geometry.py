import math

from aksa_perception import geometry
import numpy as np

LEVEL_EAST = (math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4))   # yaw 90 deg


def flat(x, y):
    return 0.0


def test_level_flight_looks_straight_down_with_nose_up():
    position, rotation = geometry.camera_pose_from_px4((10.0, 20.0, -40.0), (1, 0, 0, 0))
    # PX4 north 10, east 20 is world x 20, y 10
    np.testing.assert_allclose(position, (20.0, 10.05, 39.92), atol=1e-9)
    forward, left, up = rotation.T
    np.testing.assert_allclose(forward, (0, 0, -1), atol=1e-9)
    np.testing.assert_allclose(up, (0, 1, 0), atol=1e-9)      # image top: north, the nose
    np.testing.assert_allclose(left, (-1, 0, 0), atol=1e-9)   # image left: west


def test_image_top_follows_the_heading():
    _, rotation = geometry.camera_pose_from_px4((0, 0, -40), LEVEL_EAST)
    ray = geometry.pixel_ray(320, 0, 640, 480, rotation)
    assert ray[0] > 0.4 and abs(ray[1]) < 1e-9


def test_pixel_ray_and_project_are_inverse():
    attitude = np.array((0.9, 0.1, -0.05, 0.4))
    position, rotation = geometry.camera_pose_from_px4((5, -3, -40), attitude)
    ray = geometry.pixel_ray(100.0, 400.0, 640, 480, rotation)
    uv = geometry.project(position + 30.0 * ray, position, rotation, 640, 480)
    np.testing.assert_allclose(uv, (100.0, 400.0), atol=1e-6)


def test_intersect_sloping_terrain():
    def slope(x, y):
        return 0.05 * x

    ray = np.array((0.5, 0.0, -1.0)) / math.hypot(0.5, 1.0)
    point, distance = geometry.intersect_terrain(np.array((0.0, 0.0, 40.0)), ray, slope, above=1.0)
    assert abs(point[2] - (slope(*point[:2]) + 1.0)) < 1e-6
    assert abs(np.linalg.norm(point - (0, 0, 40)) - distance) < 1e-6


def test_flat_rays_are_rejected():
    ray = np.array((1.0, 0.0, -0.2)) / math.hypot(1.0, 0.2)
    assert geometry.intersect_terrain(np.array((0.0, 0.0, 40.0)), ray, flat) is None


def test_pose_buffer_interpolates_and_refuses_gaps():
    buffer = geometry.PoseBuffer()
    buffer.add(1.0, (0, 0, 0))
    buffer.add(1.1, (10, 0, 0))
    buffer.add(2.0, (20, 0, 0))
    np.testing.assert_allclose(buffer.at(1.05), (5, 0, 0))
    assert buffer.at(0.9) is None and buffer.at(2.1) is None and buffer.at(1.5) is None


def test_quaternion_buffer_takes_the_short_way():
    buffer = geometry.PoseBuffer(quaternion=True)
    buffer.add(0.0, (1, 0, 0, 0))
    buffer.add(0.1, (-1, 0, 0, 0))
    np.testing.assert_allclose(buffer.at(0.05), (1, 0, 0, 0))
