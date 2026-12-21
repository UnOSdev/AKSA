"""Lawnmower coverage of an arbitrary simple polygon, also a concave one.

Pure geometry (no ROS), so it can be tested without the simulator. Coordinates are PX4 local NED
metres: x north, y east. A polygon is a list of (x, y) vertices without repeating the first one.

How it works
- Lane lines, parallel to the x axis (lanes_along_x) or the y axis, are spread evenly over the
  polygon with at most lane_spacing between them, the outer ones half a spacing inside the edge
  (the camera footprint is about as wide as the spacing, so the edge strip is still covered).
- Each lane line is cut by the polygon. A convex shape gives one segment per lane; a concave
  shape can give several (a notch splits the lane).
- Segments are flown one after the other, always going on to the nearest unvisited segment end.
  Between segments that are not directly connected inside the polygon, the path bends around the
  reflex (inward pointing) corners, moved clearance metres into the polygon, so the plane does
  not cut across the excluded area.
- The polygon is first moved end_margin metres inward and the path is planned on that, because
  the plane overshoots a waypoint in its U-turn (about 7 m at 60 m spacing).
- A plane cannot turn sharply, so the margin is not enough at sharp tips. The plan is therefore
  flown in a simulation of PX4's course controller (path_prediction), and wherever the simulated
  track leaves the polygon, the waypoint just passed is pulled back along its lane, repeatedly.
  What cannot be repaired (sharp tips, narrow parts) is reported as a warning for the user.
"""
import heapq
import math

from aksa_core.path_prediction import predict_path

# Planning model of the flight: a little more pessimistic than PX4's measured behaviour. Fitted on
# test_results/08_polygon_flight: it predicts a worst excursion of 24.6 m where the real flight
# had 21.8 m (the default path_prediction constants gave 15 m). Median real speed was 13.7 m/s.
MODEL_SPEED = 13.7  # m/s
MODEL_ROLL_LAG = 0.8  # s
MODEL_MAX_ACCEL = 9.81 * math.tan(math.radians(42.0))  # m/s2, instead of FW_R_LIM 50 deg
ACCEPTANCE_RADIUS = 35.0  # m, as in coverage_planner
TURN_RADIUS = 40.0  # m, used to price turns when choosing the next segment
SHARP_ANGLE = 50.0  # degrees, corners sharper than this are reported
MAX_UNCOVERED = 0.015  # share of the polygon that may stay uncovered before patch lanes are added
MIN_LANE_GAP = 45.0  # m, closest a patch lane may come to another lane

EDGE_TOLERANCE = 0.5  # m, a point this close to an edge counts as on it
SAMPLE_STEP = 4.0  # m, spacing of the points that test whether a segment stays inside


def signed_area(polygon):
    """Positive if the vertices run counter-clockwise in the (x, y) plane."""
    total = 0.0
    for (x1, y1), (x2, y2) in zip(polygon, polygon[1:] + polygon[:1]):
        total += x1 * y2 - x2 * y1
    return total / 2.0


def _orientation(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _cross_properly(a, b, c, d):
    """True if segments ab and cd cross at a point inside both (touching ends do not count).

    Orientations are divided by the segment length, so they are distances in metres, and a point
    within a micrometre of the other line counts as on it (a lane end lies exactly on an edge).
    """
    def side(p, q, r):
        length = math.hypot(q[0] - p[0], q[1] - p[1])
        value = _orientation(p, q, r) / length if length else 0.0
        return 0.0 if abs(value) < 1e-6 else value

    o1, o2 = side(a, b, c), side(a, b, d)
    o3, o4 = side(c, d, a), side(c, d, b)
    return o1 * o2 < 0 and o3 * o4 < 0


def _distance_to_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2))
    return math.hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy))


def point_in_polygon(p, polygon):
    """Ray casting test; points exactly on an edge may go either way (use inside_or_on)."""
    inside = False
    for (x1, y1), (x2, y2) in zip(polygon, polygon[1:] + polygon[:1]):
        if (y1 > p[1]) != (y2 > p[1]) and p[0] < x1 + (p[1] - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def inside_or_on(p, polygon, tolerance=EDGE_TOLERANCE):
    if point_in_polygon(p, polygon):
        return True
    return any(_distance_to_segment(p, a, b) <= tolerance
               for a, b in zip(polygon, polygon[1:] + polygon[:1]))


def distance_to_boundary(p, polygon):
    return min(_distance_to_segment(p, a, b) for a, b in zip(polygon, polygon[1:] + polygon[:1]))


def segment_inside(a, b, polygon, tolerance=EDGE_TOLERANCE, step=SAMPLE_STEP):
    """True if the straight line from a to b stays inside the polygon (or on its edge)."""
    for c, d in zip(polygon, polygon[1:] + polygon[:1]):
        if _cross_properly(a, b, c, d):
            return False
    count = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
    return all(inside_or_on((a[0] + (b[0] - a[0]) * i / count, a[1] + (b[1] - a[1]) * i / count),
                            polygon, tolerance) for i in range(count + 1))


def validate_polygon(polygon, min_area=2500.0):
    """Return an error text, or None if the polygon can be searched."""
    if len(polygon) < 3:
        return "a polygon needs at least 3 vertices"
    n = len(polygon)
    for i in range(n):
        if math.hypot(polygon[i][0] - polygon[(i + 1) % n][0],
                      polygon[i][1] - polygon[(i + 1) % n][1]) < 1.0:
            return "two neighbouring vertices are closer than 1 m"
        for j in range(i + 1, n):
            if j == i + 1 or (i == 0 and j == n - 1):
                continue
            if _cross_properly(polygon[i], polygon[(i + 1) % n], polygon[j], polygon[(j + 1) % n]):
                return "the edges cross each other"
    if abs(signed_area(polygon)) < min_area:
        return f"the area is under {min_area:.0f} m2"
    return None


def inset_polygon(polygon, distance):
    """Move every edge distance metres inward (mitred corners). Returns (polygon, distance used).

    If the result is not a valid simple polygon lying inside the original (thin parts, sharp
    spikes), smaller distances are tried, and at last the original polygon is returned.
    """
    sign = 1.0 if signed_area(polygon) > 0 else -1.0
    n = len(polygon)
    for factor in (1.0, 0.7, 0.5, 0.3):
        d = distance * factor
        if d <= 0:
            break
        out = []
        for i in range(n):
            prev, v, nxt = polygon[i - 1], polygon[i], polygon[(i + 1) % n]
            e1 = (v[0] - prev[0], v[1] - prev[1])
            e2 = (nxt[0] - v[0], nxt[1] - v[1])
            l1, l2 = math.hypot(*e1), math.hypot(*e2)
            n1 = (-e1[1] / l1 * sign, e1[0] / l1 * sign)  # inward normals
            n2 = (-e2[1] / l2 * sign, e2[0] / l2 * sign)
            denominator = max(1.0 + n1[0] * n2[0] + n1[1] * n2[1], 0.15)
            ox, oy = (n1[0] + n2[0]) / denominator * d, (n1[1] + n2[1]) / denominator * d
            length = math.hypot(ox, oy)
            if length > 3.0 * d:
                ox, oy = ox / length * 3.0 * d, oy / length * 3.0 * d
            out.append((v[0] + ox, v[1] + oy))
        if validate_polygon(out, min_area=100.0) is None and all(
                point_in_polygon(q, polygon) and distance_to_boundary(q, polygon) >= 0.8 * d
                for q in out) and all(
                segment_inside(a, b, polygon) for a, b in zip(out, out[1:] + out[:1])):
            return out, d
    return list(polygon), 0.0


def reflex_waypoints(polygon, clearance):
    """Points beside the reflex corners, clearance metres inside, to route around them."""
    sign = 1.0 if signed_area(polygon) > 0 else -1.0
    points = []
    n = len(polygon)
    for i in range(n):
        prev, v, nxt = polygon[i - 1], polygon[i], polygon[(i + 1) % n]
        if _orientation(prev, v, nxt) * sign >= 0:
            continue  # convex corner
        ux, uy = prev[0] - v[0], prev[1] - v[1]
        wx, wy = nxt[0] - v[0], nxt[1] - v[1]
        lu, lw = math.hypot(ux, uy), math.hypot(wx, wy)
        bx, by = ux / lu + wx / lw, uy / lu + wy / lw  # points into the excluded wedge
        lb = math.hypot(bx, by)
        if lb < 1e-6:
            continue
        p = (v[0] - bx / lb * clearance * 1.5, v[1] - by / lb * clearance * 1.5)
        if point_in_polygon(p, polygon) and distance_to_boundary(p, polygon) >= 0.7 * clearance:
            points.append(p)
    return points


def lane_segments(polygon, lane_spacing, lanes_along_x, end_margin=0.0, shift=0.0,
                  extra_lanes=(), outer=None):
    """Cut the lane lines with the polygon: a list of (lane number, start xy, end xy).

    The evenly spread lanes are moved by shift metres; extra_lanes are more lane positions, given
    as the coordinate across the lanes (y for lanes along x, x for lanes along y). If outer is
    given, the first and last lane are that far inside the extreme edges, with the lanes in
    between spread evenly (at most lane_spacing apart); otherwise the lanes are centred in equal
    strips of at most lane_spacing.
    """
    def uv(p):
        return p if lanes_along_x else (p[1], p[0])

    def xy(u, v):
        return (u, v) if lanes_along_x else (v, u)

    points = [uv(p) for p in polygon]
    v_min, v_max = min(v for _, v in points), max(v for _, v in points)
    if outer is None:
        count = max(1, int(math.ceil((v_max - v_min) / lane_spacing - 1e-9)))
        step = (v_max - v_min) / count
        base = [v_min + (k + 0.5) * step for k in range(count)]
    elif v_max - v_min - 2 * outer <= 1.0:
        base = [(v_min + v_max) / 2.0]
    else:
        count = int(math.ceil((v_max - v_min - 2 * outer) / lane_spacing - 1e-9)) + 1
        step = (v_max - v_min - 2 * outer) / (count - 1)
        base = [v_min + outer + k * step for k in range(count)]
    lanes = sorted([v + shift for v in base] + list(extra_lanes))
    segments = []
    for k, v in enumerate(lanes):
        hits = []
        for (u1, v1), (u2, v2) in zip(points, points[1:] + points[:1]):
            if (v1 <= v < v2) or (v2 <= v < v1):  # half open: a vertex on the lane counts once
                u = u1 + (v - v1) / (v2 - v1) * (u2 - u1)
                sin_angle = abs(v2 - v1) / math.hypot(u2 - u1, v2 - v1)
                hits.append((u, sin_angle))
        hits.sort()
        for j in range(0, len(hits) - 1, 2):
            (u_a, s_a), (u_b, s_b) = hits[j], hits[j + 1]
            # Clearance is wanted perpendicular to the edge; shallow edges need more along the lane
            a = u_a + min(end_margin / max(s_a, 0.3), 3.0 * end_margin)
            b = u_b - min(end_margin / max(s_b, 0.3), 3.0 * end_margin)
            if u_b - u_a < 2.0:
                continue  # a sliver
            if a > b:
                a = b = (u_a + u_b) / 2.0
            segments.append((k, xy(a, v), xy(b, v)))
    return segments


def _samples(polygon, step=6.0):
    xs, ys = [p[0] for p in polygon], [p[1] for p in polygon]
    found, x = [], min(xs)
    while x <= max(xs):
        y = min(ys)
        while y <= max(ys):
            if point_in_polygon((x, y), polygon):
                found.append((x, y))
            y += step
        x += step
    return found


def _uncovered(points, segments, half_width):
    return [p for p in points
            if not any(_distance_to_segment(p, a, b) <= half_width for _, a, b in segments)]


def plan_lanes(polygon, lane_spacing, lanes_along_x, end_margin=0.0, half_width=None,
               cover=None, outer=None):
    """Lane segments inside polygon that cover the polygon `cover` (default: the polygon itself).

    Evenly spread lanes can miss a strip when a lane falls exactly on an edge that runs along it
    (a notch edge, say). So: try a few small shifts, and if gaps remain, add lanes where they are.
    """
    half = half_width if half_width is not None else lane_spacing / 2.0 + 3.5
    samples = _samples(cover if cover is not None else polygon)
    best = None
    for shift in (0.0, -3.0, 3.0, -1.5, 1.5):
        segments = lane_segments(polygon, lane_spacing, lanes_along_x, end_margin, shift,
                                 outer=outer)
        gaps = _uncovered(samples, segments, half)
        if best is None or len(gaps) < len(best[2]):
            best = (shift, segments, gaps)
        if not gaps:
            break
    shift, segments, gaps = best
    extra = []
    across = (lambda p: p[1]) if lanes_along_x else (lambda p: p[0])
    # lane positions so far, to keep a patch lane away from them: a plane cannot turn around in
    # less than about 45 m, so a lane squeezed in beside another one would be flown badly
    lane_positions = sorted({across(a) for _, a, _ in segments})
    for _ in range(30):
        if len(gaps) <= MAX_UNCOVERED * len(samples):
            break  # small tips are left alone rather than flown with a tight extra lane
        v = min(across(p) for p in gaps)
        choice = None
        for candidate in (v + 0.6 * half, v):
            if any(abs(candidate - q) < MIN_LANE_GAP for q in lane_positions):
                continue
            trial = lane_segments(polygon, lane_spacing, lanes_along_x, end_margin, shift,
                                  extra + [candidate], outer=outer)
            left = _uncovered(gaps, trial, half)
            if choice is None or len(left) < len(choice[2]):
                choice = (candidate, trial, left)
        if choice is None or len(choice[2]) >= len(gaps):
            break  # nothing helps (a sliver the camera cannot reach)
        extra.append(choice[0])
        lane_positions.append(choice[0])
        segments, gaps = choice[1], choice[2]
    return segments


class _Router:
    """Shortest paths inside the polygon, bending only at the reflex corner points."""

    def __init__(self, polygon, clearance):
        self.polygon = polygon
        self.corners = reflex_waypoints(polygon, clearance)
        self.visible_cache = {}

    def visible(self, a, b):
        key = (a, b)
        if key not in self.visible_cache:
            self.visible_cache[key] = segment_inside(a, b, self.polygon)
        return self.visible_cache[key]

    def route(self, a, b):
        """Return (intermediate points, length) of the way from a to b inside the polygon."""
        direct = math.hypot(b[0] - a[0], b[1] - a[1])
        if self.visible(a, b):
            return [], direct
        nodes = [a, b] + self.corners
        best = {0: 0.0}
        came = {}
        queue = [(0.0, 0)]
        while queue:
            cost, i = heapq.heappop(queue)
            if i == 1:
                break
            if cost > best.get(i, math.inf):
                continue
            for j in range(len(nodes)):
                if j == i or j == 0:
                    continue
                if not self.visible(nodes[i], nodes[j]):
                    continue
                c = cost + math.hypot(nodes[j][0] - nodes[i][0], nodes[j][1] - nodes[i][1])
                if c < best.get(j, math.inf):
                    best[j], came[j] = c, i
                    heapq.heappush(queue, (c, j))
        if 1 not in best:
            return [], math.inf  # not connected inside the polygon
        path, i = [], came[1]
        while i != 0:
            path.append(nodes[i])
            i = came[i]
        return path[::-1], best[1]


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _turn_cost(position, course, entry, leave, first_node):
    """Metres of extra flying priced for the turns needed to join a segment (0 if course unknown)."""
    if course is None:
        return 0.0
    bearing = math.atan2(first_node[1] - position[1], first_node[0] - position[0])
    lane = math.atan2(leave[1] - entry[1], leave[0] - entry[0]) if leave != entry else bearing
    return TURN_RADIUS * (abs(_wrap(bearing - course)) + abs(_wrap(lane - bearing)))


def _order_segments(work, segments, start, course, clearance):
    router = _Router(work, clearance)
    todo = set(range(len(segments)))
    position, points, first = start, [], True
    while todo:
        options = sorted((math.hypot(ends[e][0] - position[0], ends[e][1] - position[1]), i, e)
                         for i in todo for ends in [segments[i][1:]] for e in (0, 1))[:8]
        best = None
        for distance, i, e in options:
            entry, leave = segments[i][1 + e], segments[i][2 - e]
            via, length = ([], distance) if first else router.route(position, entry)
            length += _turn_cost(position, course, entry, leave, via[0] if via else entry)
            if best is None or length < best[0]:
                best = (length, i, e, via)
        if best is None or math.isinf(best[0]):
            i, e, via = options[0][1], options[0][2], []  # not connected inside: fly straight
        else:
            _, i, e, via = best
        points.extend(via)
        entry, leave = segments[i][1 + e], segments[i][2 - e]
        points.append(entry)
        if leave != entry:
            points.append(leave)
            course = math.atan2(leave[1] - entry[1], leave[0] - entry[0])
        position, first = leave, False
        todo.discard(i)
    return points


def interior_angles(polygon):
    """Interior angle in degrees at every vertex (over 180 at reflex corners)."""
    sign = 1.0 if signed_area(polygon) > 0 else -1.0
    n = len(polygon)
    angles = []
    for i in range(n):
        prev, v, nxt = polygon[i - 1], polygon[i], polygon[(i + 1) % n]
        a1 = math.atan2(prev[1] - v[1], prev[0] - v[0])
        a2 = math.atan2(nxt[1] - v[1], nxt[0] - v[0])
        turn = _wrap(a1 - a2) * sign  # angle swept on the inside, from the next edge to the previous
        angles.append(math.degrees(turn if turn > 0 else turn + 2 * math.pi))
    return angles


def shape_warnings(polygon):
    """Text warnings about corners a fixed-wing plane cannot follow closely (for the user)."""
    warnings = []
    for i, angle in enumerate(interior_angles(polygon)):
        if angle < SHARP_ANGLE:
            warnings.append(f"vertex {i + 1}: the angle is only {angle:.0f} degrees; the plane "
                            f"cannot turn that tightly, so coverage and staying inside will be "
                            f"poor near this tip")
        elif angle > 360.0 - SHARP_ANGLE:
            warnings.append(f"vertex {i + 1}: a notch of only {360.0 - angle:.0f} degrees; the "
                            f"plane may cut across it")
    return warnings


def simulate(waypoints, start=None, course=None, acceptance=ACCEPTANCE_RADIUS):
    """Flight simulation of a waypoint list: ([(x, y)], [index of the waypoint being flown to])."""
    if start is None:
        start = waypoints[0]
    if course is None:
        target = waypoints[1] if len(waypoints) > 1 else waypoints[0]
        course = math.atan2(target[1] - start[1], target[0] - start[0])
    targets = []
    path = predict_path((start[0], start[1], waypoints[0][2]), course, MODEL_SPEED, 0.0,
                        waypoints, acceptance, roll_lag=MODEL_ROLL_LAG, step=0.1, point_every=2,
                        max_accel=MODEL_MAX_ACCEL, targets_out=targets)
    return [(p[0], p[1]) for p in path], targets


def worst_excursion(polygon, path, targets):
    """(depth in m, index into path, waypoint index) of the point farthest outside the polygon.

    Only points after the path first enters the polygon count (the way in from outside is free).
    """
    entered, worst = False, (0.0, 0, 0)
    for k, p in enumerate(path):
        inside = point_in_polygon(p, polygon)
        entered = entered or inside
        if entered and not inside:
            depth = distance_to_boundary(p, polygon)
            if depth > worst[0]:
                worst = (depth, k, targets[k])
    return worst


def _coverage_fraction(samples, waypoints, half_width):
    legs = list(zip(waypoints, waypoints[1:])) or [(waypoints[0], waypoints[0])]
    covered = sum(any(_distance_to_segment(p, a[:2], b[:2]) <= half_width for a, b in legs)
                  for p in samples)
    return covered / max(1, len(samples))


def repair_waypoints(polygon, waypoints, start=None, course=None, tolerance=1.0, rounds=30,
                     max_pull=25.0, half_width=33.5, penalty=30.0):
    """Pull waypoints back until the simulated flight stays within tolerance of the polygon.

    Each waypoint moves at most max_pull metres. Because pulling lanes in loses coverage and does
    not always help (a narrow part cannot be turned in), the best version seen is returned, judged
    by the excursion plus `penalty` m for every share of the polygon that loses coverage.

    Returns (waypoints, worst remaining excursion in m, number of changes, where it happens).
    """
    samples = _samples(polygon, 8.0)
    base_cover = _coverage_fraction(samples, waypoints, half_width)
    points = [list(w) for w in waypoints]
    moved = [0.0] * len(points)
    best = None
    changes = 0
    for _ in range(rounds + 1):
        path, targets = simulate([tuple(w) for w in points], start, course)
        depth, k, target = worst_excursion(polygon, path, targets)
        cover = _coverage_fraction(samples, [tuple(w) for w in points], half_width)
        score = depth + penalty * max(0.0, base_cover - cover)
        if best is None or score < best[0]:
            best = (score, [list(w) for w in points], depth, path[k] if depth > 0 else None, changes)
        if depth <= tolerance or _ == rounds:
            break
        # the waypoint just passed starts the turn that overshoots: shorten the lane before it
        done = False
        for j in dict.fromkeys((max(target - 1, 0), target)):
            j = min(j, len(points) - 1)
            anchor = j - 1 if j > 0 else min(1, len(points) - 1)
            ax, ay = points[anchor][0], points[anchor][1]
            leg = math.hypot(points[j][0] - ax, points[j][1] - ay)
            room = max_pull - moved[j]
            if leg < 1.0 or room < 1.0:
                continue
            for fraction in (1.0, 0.5, 0.25):
                shift = min((depth + 3.0) * fraction, 0.8 * leg, room)
                moved_to = [points[j][0] + (ax - points[j][0]) / leg * shift,
                            points[j][1] + (ay - points[j][1]) / leg * shift]
                # the lane before stays on its own line; the leg after must stay inside
                if j + 1 < len(points) and not segment_inside(
                        tuple(moved_to), (points[j + 1][0], points[j + 1][1]), polygon):
                    continue
                points[j][0], points[j][1] = moved_to
                moved[j] += shift
                done = True
                break
            if done:
                break
        if not done:
            break
        changes += 1
    _, points, depth, where, changes = best
    merged = [points[0]]
    for idx in range(1, len(points)):  # drop waypoints that ended up on top of each other
        q = points[idx]
        close = math.hypot(q[0] - merged[-1][0], q[1] - merged[-1][1]) < 8.0
        if close and (idx + 1 == len(points) or segment_inside(
                (merged[-1][0], merged[-1][1]), (points[idx + 1][0], points[idx + 1][1]), polygon)):
            continue
        merged.append(q)
    return [tuple(q) for q in merged], depth, changes, where


class PolygonPlan:
    """Result of plan_polygon: the waypoints, what the simulated flight does, and warnings."""

    def __init__(self, waypoints, predicted_outside, changes, warnings, where=None):
        self.where = where  # (x, y) of the worst predicted excursion, if any
        self.waypoints = waypoints
        self.predicted_outside = predicted_outside  # m, worst excursion in the flight simulation
        self.changes = changes  # waypoints pulled back by the repair
        self.warnings = warnings


def plan_polygon(polygon, lane_spacing, altitude, start, lanes_along_x, course=None,
                 end_margin=10.0, clearance=15.0, repair=True):
    """Waypoints (x, y, altitude) that sweep the polygon, plus a report (PolygonPlan).

    The path is planned on the polygon moved end_margin metres inward, begins at the segment end
    that is cheapest to reach from start (flying at `course`, radians from north through east, if
    given), and is then repaired against a flight simulation. The first leg from start is a
    straight line, even if start is outside the polygon.
    """
    error = validate_polygon(polygon)
    if error:
        raise ValueError(error)
    warnings = shape_warnings(polygon)
    half = lane_spacing / 2.0 + 3.5
    work, margin = inset_polygon(polygon, end_margin)
    if margin < 0.99 * end_margin:
        warnings.append(f"narrow parts: the safety margin had to shrink from {end_margin:.0f} m "
                        f"to {margin:.0f} m")
    outer = max(0.0, min(lane_spacing / 2.0 - margin, half - 2.0 * margin))
    segments = plan_lanes(work, lane_spacing, lanes_along_x, 0.0, half, cover=polygon, outer=outer)
    if not segments:
        return PolygonPlan([], 0.0, 0, warnings)
    short = [(a, b) for _, a, b in segments
             if 0 < math.hypot(b[0] - a[0], b[1] - a[1]) < 2.0 * ACCEPTANCE_RADIUS]
    if short:
        a, b = short[0]
        warnings.append(f"{len(short)} lane(s) shorter than {2 * ACCEPTANCE_RADIUS:.0f} m, for "
                        f"example near ({(a[0] + b[0]) / 2:.0f}, {(a[1] + b[1]) / 2:.0f}): the "
                        f"plane cannot turn around in so narrow a part")
    points = _order_segments(work, segments, start, course, clearance)
    waypoints = [(x, y, altitude) for x, y in points]
    depth, changes, where = 0.0, 0, None
    if repair and len(waypoints) > 1:
        # Tried 2026-12-02 and dropped (no offline gain): simulating from the real start and
        # heading, a second order that ignores the heading, and flying the list backwards (its
        # long first leg can cut across concave shapes). The excursions left on rotated passes
        # are the turn-around at the pass start, where the plane already points out of the area.
        best = repair_waypoints(polygon, waypoints)
        waypoints, depth, changes, where = best
        if depth > 3.0 and where is not None:
            warnings.append(f"even after adjusting the path, the plane is expected to leave the "
                            f"area by up to {depth:.0f} m near ({where[0]:.0f}, {where[1]:.0f}) "
                            f"(sharp tip or narrow part)")
    return PolygonPlan(waypoints, depth, changes, warnings, where)


def polygon_lawnmower(polygon, lane_spacing, altitude, start, lanes_along_x,
                      end_margin=10.0, clearance=15.0, course=None, repair=True):
    """Just the waypoints of plan_polygon."""
    return plan_polygon(polygon, lane_spacing, altitude, start, lanes_along_x, course,
                        end_margin, clearance, repair).waypoints


def path_leaves_polygon(polygon, waypoints, skip_first_leg=True, tolerance=EDGE_TOLERANCE):
    """Return the legs of a waypoint list that leave the polygon, as (index, a, b) tuples."""
    bad = []
    xy = [(w[0], w[1]) for w in waypoints]
    for i in range(1 if skip_first_leg else 0, len(xy) - 1):
        if not segment_inside(xy[i], xy[i + 1], polygon, tolerance):
            bad.append((i, xy[i], xy[i + 1]))
    return bad
