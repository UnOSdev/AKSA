"""Offline tests of the polygon lawnmower (no ROS, no simulator)."""
import math

import pytest

from aksa_core.polygon_coverage import (
    interior_angles,
    inside_or_on,
    lane_segments,
    path_leaves_polygon,
    plan_polygon,
    repair_waypoints,
    shape_warnings,
    simulate,
    worst_excursion,
    point_in_polygon,
    polygon_lawnmower,
    validate_polygon,
)

SPACING = 60.0
FOOTPRINT_HALF = 33.5  # m, half the camera footprint at 40 m altitude

RECTANGLE = [(100, -150), (400, -150), (400, 150), (100, 150)]
TRIANGLE = [(100, -150), (400, 0), (100, 150)]
L_SHAPE = [(100, -150), (400, -150), (400, 0), (250, 0), (250, 150), (100, 150)]
# two arms joined at the south end, a notch between them
U_SHAPE = [(100, -150), (400, -150), (400, -90), (200, -90), (200, 90), (400, 90), (400, 150),
           (100, 150)]
# hand-drawn looking, concave
IRREGULAR = [(120, -140), (260, -100), (390, -130), (360, -20), (300, 60), (380, 140),
             (230, 120), (150, 150), (170, 20)]
SHAPES = {"rectangle": RECTANGLE, "triangle": TRIANGLE, "L": L_SHAPE, "U": U_SHAPE,
          "irregular": IRREGULAR}


def _distance_to_leg(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2))
    return math.hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy))


def _coverage(polygon, waypoints):
    legs = list(zip(waypoints, waypoints[1:])) or [(waypoints[0], waypoints[0])]
    xs, ys = [p[0] for p in polygon], [p[1] for p in polygon]
    total = covered = 0
    x = min(xs)
    while x <= max(xs):
        y = min(ys)
        while y <= max(ys):
            if point_in_polygon((x, y), polygon):
                total += 1
                covered += any(_distance_to_leg((x, y), a[:2], b[:2]) <= FOOTPRINT_HALF
                               for a, b in legs)
            y += 5.0
        x += 5.0
    return covered / total


@pytest.mark.parametrize("name", SHAPES)
@pytest.mark.parametrize("along_x", [True, False])
def test_path_stays_inside(name, along_x):
    polygon = SHAPES[name]
    start = polygon[0]
    waypoints = polygon_lawnmower(polygon, SPACING, -40.0, start, along_x)
    assert waypoints, "no path"
    assert all(inside_or_on((w[0], w[1]), polygon) for w in waypoints)
    assert path_leaves_polygon(polygon, waypoints) == []
    assert all(w[2] == -40.0 for w in waypoints)


@pytest.mark.parametrize("name", SHAPES)
@pytest.mark.parametrize("along_x", [True, False])
@pytest.mark.parametrize("margin", [0.0, 10.0])
def test_area_is_covered(name, along_x, margin):
    polygon = SHAPES[name]
    waypoints = polygon_lawnmower(polygon, SPACING, -40.0, polygon[0], along_x, end_margin=margin,
                                  repair=False)
    # small tips may stay uncovered instead of getting a tight extra lane (MAX_UNCOVERED)
    assert _coverage(polygon, waypoints) >= 0.92


def test_lane_spacing_is_never_exceeded():
    for polygon in SHAPES.values():
        ks = sorted({k for k, _, _ in lane_segments(polygon, SPACING, True)})
        ys = sorted({s[1][1] for s in lane_segments(polygon, SPACING, True)})
        assert all(b - a <= SPACING + 1e-6 for a, b in zip(ys, ys[1:]))
        assert ks[0] == 0


def test_rectangle_is_a_plain_boustrophedon():
    segments = lane_segments(RECTANGLE, SPACING, True)
    assert len(segments) == 5  # 300 m / 60 m, one segment per lane
    waypoints = polygon_lawnmower(RECTANGLE, SPACING, -40.0, (100, -150), True, end_margin=0.0)
    assert len(waypoints) == 10
    # lanes alternate direction
    xs = [w[0] for w in waypoints]
    assert xs[0:4] == [100, 400, 400, 100]


def test_concave_shapes_split_lanes():
    # the notch of the U splits the middle lanes into two segments
    assert len(lane_segments(U_SHAPE, SPACING, False)) > len(lane_segments(RECTANGLE, SPACING, False))
    ks = [k for k, _, _ in lane_segments(U_SHAPE, SPACING, False)]
    assert len(ks) > len(set(ks))


def test_end_margin_pulls_ends_in():
    plain = lane_segments(RECTANGLE, SPACING, True, 0.0)
    pulled = lane_segments(RECTANGLE, SPACING, True, 10.0)
    for (_, a0, b0), (_, a1, b1) in zip(plain, pulled):
        assert a1[0] - a0[0] == pytest.approx(10.0)
        assert b0[0] - b1[0] == pytest.approx(10.0)


def test_every_waypoint_keeps_distance_from_edges_with_margin():
    from aksa_core.polygon_coverage import distance_to_boundary
    for name in SHAPES:
        for along_x in (True, False):
            polygon = SHAPES[name]
            waypoints = polygon_lawnmower(polygon, SPACING, -40.0, polygon[0], along_x,
                                          end_margin=10.0, repair=False)
            low = min(distance_to_boundary((w[0], w[1]), polygon) for w in waypoints)
            assert low >= 9.0, (name, along_x, low)
            # also the legs between the waypoints, not only their ends
            legs = list(zip(waypoints, waypoints[1:]))
            for a, b in legs:
                mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
                assert distance_to_boundary(mid, polygon) >= 9.0, (name, along_x, mid)


def test_second_pass_starts_where_the_first_ended():
    first = polygon_lawnmower(IRREGULAR, SPACING, -40.0, IRREGULAR[0], True)
    second = polygon_lawnmower(IRREGULAR, SPACING, -40.0, first[-1][:2], False)
    gap = math.hypot(second[0][0] - first[-1][0], second[0][1] - first[-1][1])
    assert gap < SPACING  # the second pass begins at the end the plane just reached


def test_start_outside_the_polygon_is_allowed():
    waypoints = polygon_lawnmower(L_SHAPE, SPACING, -40.0, (0.0, 0.0), True)
    assert path_leaves_polygon(L_SHAPE, waypoints) == []


def test_clockwise_and_counter_clockwise_agree():
    a = polygon_lawnmower(U_SHAPE, SPACING, -40.0, U_SHAPE[0], True)
    b = polygon_lawnmower(U_SHAPE[::-1], SPACING, -40.0, U_SHAPE[0], True)
    assert path_leaves_polygon(U_SHAPE, a) == [] and path_leaves_polygon(U_SHAPE, b) == []


def test_invalid_polygons_are_rejected():
    assert validate_polygon([(0, 0), (10, 0)]) is not None  # two vertices
    bowtie = [(100, -100), (300, 100), (300, -100), (100, 100)]
    assert "cross" in (validate_polygon(bowtie) or "")
    tiny = [(0, 0), (10, 0), (10, 10), (0, 10)]
    assert validate_polygon(tiny) is not None
    assert validate_polygon(RECTANGLE) is None
    with pytest.raises(ValueError):
        polygon_lawnmower(bowtie, SPACING, -40.0, (0, 0), True)


def _predicted(polygon, waypoints):
    path, targets = simulate(waypoints)
    return worst_excursion(polygon, path, targets)[0]


@pytest.mark.parametrize("name,along_x", [("triangle", True), ("irregular", True)])
def test_repair_removes_the_predicted_overshoot(name, along_x):
    polygon = SHAPES[name]
    plain = plan_polygon(polygon, SPACING, -40.0, polygon[0], along_x, repair=False)
    assert _predicted(polygon, plain.waypoints) > 10.0  # a case that really needs it
    repaired = repair_waypoints(polygon, plain.waypoints, max_pull=45.0)[0]
    assert _predicted(polygon, repaired) <= 3.0
    assert path_leaves_polygon(polygon, repaired) == []
    assert _coverage(polygon, repaired) >= 0.90


@pytest.mark.parametrize("name", SHAPES)
@pytest.mark.parametrize("along_x", [True, False])
def test_repair_never_makes_it_worse(name, along_x):
    polygon = SHAPES[name]
    plain = plan_polygon(polygon, SPACING, -40.0, polygon[0], along_x, repair=False)
    repaired = repair_waypoints(polygon, plain.waypoints)[0]
    assert _predicted(polygon, repaired) <= _predicted(polygon, plain.waypoints) + 0.5


def test_interior_angles():
    assert interior_angles(RECTANGLE) == pytest.approx([90, 90, 90, 90])
    assert interior_angles(RECTANGLE[::-1]) == pytest.approx([90, 90, 90, 90])
    angles = interior_angles(L_SHAPE)
    assert max(angles) == pytest.approx(270.0)  # the reflex corner of the L


def test_warnings_name_what_the_plane_cannot_do():
    assert shape_warnings(RECTANGLE) == []
    assert plan_polygon(RECTANGLE, SPACING, -40.0, RECTANGLE[0], True).warnings == []
    spike = [(100, -60), (400, 0), (100, 60)]  # a sharp tip, about 23 degrees
    assert any("only" in w and "degrees" in w for w in shape_warnings(spike))
    # narrow arms of the U: lanes too short to turn around in
    assert any("lane" in w for w in plan_polygon(U_SHAPE, SPACING, -40.0, U_SHAPE[0], False).warnings)


def test_course_does_not_break_the_plan():
    for course in (0.0, math.pi / 2, math.pi, -math.pi / 2):
        waypoints = polygon_lawnmower(IRREGULAR, SPACING, -40.0, IRREGULAR[0], True, course=course)
        assert path_leaves_polygon(IRREGULAR, waypoints) == []
