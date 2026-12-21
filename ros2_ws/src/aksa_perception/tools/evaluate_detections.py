#!/usr/bin/env python3
"""
Score /aksa/detections against Gazebo ground truth while the simulation runs.

Usage (workspace sourced, simulation and perception_node running):
    GZ_IP=127.0.0.1 python3 evaluate_detections.py result.json --seconds 360

A "visit" is one stretch during which a human or animal is inside the camera frame (hidden by
trees or not); visits shorter than --min-visit are ignored. A visit is found if a detection
within --match metres of that entity was stamped during it. A track (one detection id) is
counted as the entity most of its messages matched, with the label of its last message; it is
false if most messages match nothing. A track whose last label is "other" was withdrawn by the
node: it is only counted as withdrawn.
"""
import argparse
import collections
import json
import math
import time

from aksa_interfaces.msg import Detection
from aksa_perception import geometry
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

VEHICLE = 'rc_cessna_0'
CAMERA_IN_MODEL = np.array([0.05, 0.0, -0.30])
CAMERA_AXES_IN_MODEL = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])


def in_view(vehicle, entity, max_off_nadir=math.radians(45)):
    """Whether an entity pose [x y z ...] is inside the thermal frame of a vehicle pose."""
    rotation = geometry.quaternion_matrix(vehicle[3:7])
    camera = vehicle[:3] + rotation @ CAMERA_IN_MODEL
    axes = rotation @ CAMERA_AXES_IN_MODEL
    offset = entity[:3] + (0, 0, 0.7) - camera
    if -offset[2] < math.cos(max_off_nadir) * np.linalg.norm(offset):
        return False
    uv = geometry.project(camera + offset, camera, axes, 640, 480)
    return uv is not None and 5 <= uv[0] < 635 and 5 <= uv[1] < 475


def score(samples, detections, match, min_visit):
    """Compare detections with truth samples [(stamp, {name: pose})]."""
    final = {d['id']: d['label'] for d in detections}
    times = np.array([t for t, _ in samples])
    visits = []
    names = sorted({n for _, d in samples for n in d if n != VEHICLE})
    for name in names:
        seen = [t for t, d in samples if VEHICLE in d and name in d
                and in_view(d[VEHICLE], d[name])]
        start = last = None
        for t in seen + [math.inf]:
            if start is not None and t - last > 5.0:
                if last - start >= min_visit:
                    visits.append({'name': name, 'start': start, 'end': last, 'found': False})
                start = None
            if start is None:
                start = t
            last = t
    tracks = collections.defaultdict(list)
    for d in detections:
        _, truth = samples[int(np.argmin(np.abs(times - d['stamp'])))]
        near = sorted(
            (math.hypot(d['east'] - p[0], d['north'] - p[1]), n)
            for n, p in truth.items() if n != VEHICLE)
        d['match'], d['error'] = (near[0][1], near[0][0]) if near and near[0][0] <= match \
            else (None, None)
        if final[d['id']] == 'other':
            continue
        tracks[d['id']].append(d)
        for v in visits:
            if v['name'] == d['match'] and v['start'] - 1.0 <= d['stamp'] <= v['end'] + 1.0:
                v['found'] = True
    summary = []
    for i, messages in sorted(tracks.items()):
        name = collections.Counter(m['match'] for m in messages).most_common(1)[0][0]
        last = messages[-1]
        errors = [m['error'] for m in messages if m['match'] == name and name]
        summary.append({'id': i, 'entity': name, 'label': last['label'],
                        'error': float(np.median(errors)) if errors else None,
                        'north': last['north'], 'east': last['east']})
    return visits, summary


def report(visits, tracks, detections):
    for kind in ('human', 'animal'):
        mine = [v for v in visits if v['name'].startswith(kind)]
        found = sum(v['found'] for v in mine)
        print(f'{kind} visits found: {found} of {len(mine)}; entities found: '
              f"{len({v['name'] for v in mine if v['found']})} of "
              f"{len({v['name'] for v in mine})}")
    real = [t for t in tracks if t['entity']]
    print(f'tracks: {len(tracks)}, on a real target {len(real)}, false {len(tracks) - len(real)}')
    for kind in ('human', 'animal'):
        labelled = [t for t in tracks if t['label'] == kind]
        right = sum(bool(t['entity']) and t['entity'].startswith(kind) for t in labelled)
        actual = [t for t in real if t['entity'].startswith(kind)]
        hit = sum(t['label'] == kind for t in actual)
        print(f'{kind}: labelled {len(labelled)}, correct {right} '
              f'(precision {right / max(len(labelled), 1):.0%}); of {len(actual)} real {kind} '
              f'tracks {hit} labelled correctly')
    withdrawn = {d['id']: d for d in detections if d['label'] == 'other'}
    withdrawn = [d for i, d in withdrawn.items() if i not in {t['id'] for t in tracks}]
    print(f'withdrawn as "other" after being reported: {len(withdrawn)}, '
          f"of them near a real target {sum(bool(d['match']) for d in withdrawn)}")
    errors = [d['error'] for d in detections
              if d['error'] is not None and d['id'] in {t['id'] for t in tracks}]
    if errors:
        print(f'position error of matched messages: median {np.median(errors):.2f} m, '
              f'p90 {np.percentile(errors, 90):.2f} m ({len(errors)} messages)')


def main():
    ap = argparse.ArgumentParser(description='Score /aksa/detections against ground truth.')
    ap.add_argument('out')
    ap.add_argument('--seconds', type=float, default=360.0, help='wall-clock recording time')
    ap.add_argument('--match', type=float, default=5.0)
    ap.add_argument('--min-visit', type=float, default=1.0, help='sim seconds')
    ap.add_argument('--world', default='aksa_forest')
    args = ap.parse_args()

    samples, detections = [], []

    def on_poses(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        if samples and stamp - samples[-1][0] < 0.1:
            return
        found = {}
        for p in msg.pose:
            if p.name == VEHICLE or p.name.startswith(('human_', 'animal_')):
                o, x = p.orientation, p.position
                found[p.name] = np.array([x.x, x.y, x.z, o.w, o.x, o.y, o.z])
        samples.append((stamp, found))

    def on_detection(m):
        detections.append({
            'stamp': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 'id': m.id,
            'label': m.label, 'confidence': m.confidence, 'north': m.north, 'east': m.east,
            'hits': m.hits, 'thumbnail_bytes': len(m.thumbnail.data)})

    gz = GzNode()
    gz.subscribe(Pose_V, f'/world/{args.world}/dynamic_pose/info', on_poses)
    rclpy.init()
    node = rclpy.create_node('evaluate_detections')
    node.create_subscription(
        Detection, '/aksa/detections', on_detection,
        QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end = time.time() + args.seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    rclpy.shutdown()

    visits, tracks = score(list(samples), detections, args.match, args.min_visit)
    with open(args.out, 'w') as f:
        json.dump({'visits': visits, 'tracks': tracks, 'detections': detections}, f, indent=1)
    if samples:
        print(f'sim {samples[0][0]:.0f}-{samples[-1][0]:.0f} s, {len(detections)} messages')
    report(visits, tracks, detections)


if __name__ == '__main__':
    main()
