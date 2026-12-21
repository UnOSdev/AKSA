"""Predict the ground track the plane will fly through the remaining waypoints.

A small copy of what PX4 does in Offboard with a single position setpoint: it steers the course
toward the waypoint with lateral acceleration k * V * sin(course error), held at k * V beyond
90 degrees (AirspeedDirectionController). k = 4 pi * NPFG_DAMPING / NPFG_PERIOD, and the
acceleration is limited by the bank angle FW_R_LIM. The plane reaches that bank with a lag,
modelled as first order. 0.4 s (PX4's roll time constant FW_R_TC) gave the closest curve against
logged flights. Wind is ignored (the simulation has none).

Coordinates are PX4 local NED: x north, y east, course measured from north toward east.
"""
import math

GRAVITY = 9.81
COURSE_GAIN = 4.0 * math.pi * 0.7 / 12.0  # NPFG_DAMPING 0.7, NPFG_PERIOD 12 s
MAX_LATERAL_ACCEL = GRAVITY * math.tan(math.radians(50.0))  # FW_R_LIM
ROLL_LAG = 0.4  # seconds


def predict_path(
    position,
    course,
    speed,
    lateral_accel,
    waypoints,
    acceptance_radius,
    roll_lag=ROLL_LAG,
    step=0.1,
    point_every=5,
    max_time=300.0,
    max_accel=MAX_LATERAL_ACCEL,
    targets_out=None,
):
    """Return [(x, y, z), ...] from the current position until the last waypoint is reached.

    position is (x, y, z), course and lateral_accel (positive to the right) describe the current
    turn, and waypoints are the (x, y, z) targets still ahead, nearest first. A waypoint counts as
    reached within acceptance_radius, as in coverage_planner. Altitude is blended linearly toward
    each waypoint, which is enough for drawing. max_accel overrides the bank limit; if targets_out
    is a list, the index of the waypoint being flown to is appended for every returned point
    (the final point gets the last index).
    """
    x, y, z = position
    path = [(x, y, z)]
    if targets_out is not None:
        targets_out.append(0)
    accel = lateral_accel
    targets = list(waypoints)
    index = 0
    for n in range(1, int(max_time / step) + 1):
        while index < len(targets) and math.dist((x, y, z), targets[index]) < acceptance_radius:
            index += 1
        if index >= len(targets):
            break
        tx, ty, tz = targets[index]
        error = math.atan2(ty - y, tx - x) - course
        error = math.atan2(math.sin(error), math.cos(error))
        turn = math.sin(error) if abs(error) < math.pi / 2 else math.copysign(1.0, error)
        command = max(-max_accel, min(max_accel, COURSE_GAIN * speed * turn))
        accel += (command - accel) * min(1.0, step / roll_lag)
        course += accel / speed * step
        x += speed * math.cos(course) * step
        y += speed * math.sin(course) * step
        remaining = math.hypot(tx - x, ty - y)
        z += (tz - z) * min(1.0, speed * step / max(remaining, speed * step))
        if n % point_every == 0:
            path.append((x, y, z))
            if targets_out is not None:
                targets_out.append(index)
    if path[-1] != (x, y, z):
        path.append((x, y, z))
        if targets_out is not None:
            targets_out.append(min(index, len(targets) - 1))
    return path
