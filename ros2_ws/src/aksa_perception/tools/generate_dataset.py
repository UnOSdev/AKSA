#!/usr/bin/env python3
"""
Render a labelled crop dataset for the human / animal / other classifier.

Usage (workspace sourced, no flight simulation needed):
    python3 generate_dataset.py OUT_DIR [--scenes 600] [--test-only MODEL ...]

A headless Gazebo renders forest worlds from the world generator. For every scene the camera
(the two sensors of rc_cessna, at a random height and attitude) and some people and animals are
moved to new places. The crops are cut with the code perception_node uses: thermal hot regions,
then the matching RGB square. Each scene is rendered a second time with the people and animals
taken away: a hot region that vanishes is one of them, one that stays is "other" (warm rocks).

Writes OUT_DIR/<split>/<label>/<name>.png (the folder layout of a YOLO classification set),
OUT_DIR/samples.jsonl (model, view, size and box of every crop) and OUT_DIR/meta.json. The
generated worlds go to OUT_DIR_worlds.

Splits use different worlds. "test" is rendered in the flight world, which training never sees,
with every model; the --test-only models appear in no other split.
"""
import argparse
import collections
import json
import math
import multiprocessing as mp
import os
import queue
import random
import signal
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ElementTree

HERE = os.path.dirname(os.path.realpath(__file__))
BRINGUP_TOOLS = os.path.join(HERE, '..', '..', 'aksa_bringup', 'tools')
sys.path.insert(0, BRINGUP_TOOLS)
# A private partition keeps this server and a running flight simulation apart.
os.environ['GZ_PARTITION'] = 'aksa_dataset'
os.environ['GZ_IP'] = '127.0.0.1'

from aksa_bringup.terrain import Terrain                                  # noqa: E402
from aksa_perception import geometry                                      # noqa: E402
from aksa_perception.candidates import find_candidates, rgb_crop          # noqa: E402
from ament_index_python.packages import get_package_share_directory       # noqa: E402
import cv2                                                                # noqa: E402
import generate_forest_world as forest                                    # noqa: E402
from gz.msgs10.image_pb2 import Image as GzImage                          # noqa: E402
import numpy as np                                                        # noqa: E402

PX4_DIR = '/root/workspace/PX4-Autopilot'
CAMERA = 'dataset_camera'
CAMERA_TOPICS = {'rgb_camera': 'aksa_dataset/rgb', 'thermal_camera': 'aksa_dataset/thermal'}
THERMAL_SIZE = (640, 480)
STEP_S = 0.004           # physics step of the generated worlds
STEPS_PER_RENDER = 50    # two camera periods: the second frame surely shows the new poses
THRESHOLD_K = 300.0      # as in perception_node
# split: [(world seed, warm rocks)]; None keeps the default, which for seed 1 is the flight world
WORLDS = {'train': [(11, 60), (12, 60), (13, 60)], 'val': [(14, 60)], 'test': [(1, None)]}
SCENE_SHARE = {'train': 1.0, 'val': 0.25, 'test': 0.5}
# Never seen in training: bright and dark clothes, a sitting child, and one animal species
TEST_ONLY = ('person_nurse', 'person_scrubs', 'person_kid_sitting', 'animal_lion')


def quaternion_product(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def axis_quaternion(axis, angle):
    q = [math.cos(angle / 2), 0.0, 0.0, 0.0]
    q[1 + axis] = math.sin(angle / 2)
    return tuple(q)


def camera_quaternion(roll, pitch, yaw):
    """World orientation of the downward camera on a vehicle with this attitude (ENU)."""
    q = axis_quaternion(2, yaw)
    for part in (axis_quaternion(1, pitch), axis_quaternion(0, roll),
                 axis_quaternion(1, math.pi / 2)):
        q = quaternion_product(q, part)
    return q


def camera_sensors(model_sdf):
    """Return the camera sensors of the flight model, publishing on this tool's own topics."""
    found = {}
    for sensor in ElementTree.parse(model_sdf).iter('sensor'):
        name = sensor.get('name')
        if name in CAMERA_TOPICS:
            sensor.find('topic').text = CAMERA_TOPICS[name]
            found[name] = ElementTree.tostring(sensor, encoding='unicode')
    if len(found) != len(CAMERA_TOPICS):
        raise SystemExit(f'{model_sdf} lacks one of the sensors {list(CAMERA_TOPICS)}')
    return ''.join(found.values())


class World:
    """A generated forest with a camera and a pool of movable people and animals."""

    def __init__(self, folder, seed, warm_rocks, models, copies, sensors):
        stem = f'dataset_s{seed}'
        command = [sys.executable, os.path.join(BRINGUP_TOOLS, 'generate_forest_world.py'),
                   '--out', os.path.join(folder, stem + '.sdf'), '--seed', str(seed),
                   '--humans', '0', '--animals', '0',
                   '--models-dir', os.path.join(folder, 'models')]
        if warm_rocks is not None:
            command += ['--warm-rocks', str(warm_rocks)]
        subprocess.run(command, check=True, stdout=subprocess.DEVNULL)
        with open(os.path.join(folder, stem + '.scenario.json')) as f:
            settings = json.load(f)['generator']
        self.terrain = Terrain.load(os.path.join(folder, stem + '.terrain.json'))
        layout = forest.make_layout(settings, self.terrain)
        self.warm_rocks = [r for r in layout['rocks'] if r['kind'] == 'warm']
        self.obstacles = forest.walking_obstacles(layout)
        self.obstacles += [(r['x'], r['y'], r['size'][0] / 2 + 1.5) for r in self.warm_rocks]

        self.entities = {}   # name -> (kind, model)
        parts = [f'    <model name="{CAMERA}"><pose>0 0 100 0 1.5708 0</pose><link name="link">'
                 f'<gravity>false</gravity><kinematic>true</kinematic>{sensors}</link></model>']
        for kind, spec in models:
            for i in range(copies):
                name = f"{kind}_{spec['model']}_{i}"
                sdf, _ = forest.entity(random.Random(name), name, kind, spec, self.terrain,
                                       forest.walking_obstacles(layout))
                parts.append(sdf)
                self.entities[name] = (kind, spec['model'])
        with open(os.path.join(folder, stem + '.sdf')) as f:
            text = f.read()
        self.path = os.path.join(folder, stem + '_rig.sdf')
        with open(self.path, 'w') as f:
            f.write(text.replace(forest.FOOTER, '\n'.join(parts) + '\n' + forest.FOOTER))


def command_process(pipe):
    """
    Child process: send pose and step requests to Gazebo.

    Blocking gz-transport requests time out in a process that also has subscriptions (see
    entity_mover), so the requests live here and the image subscriptions in the parent.
    """
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.world_control_pb2 import WorldControl
    from gz.transport13 import Node
    node = Node()
    while True:
        kind, value = pipe.recv()
        if kind == 'poses':
            request = Pose_V()
            for name, position, q in value:
                pose = request.pose.add()
                pose.name = name
                pose.position.x, pose.position.y, pose.position.z = position
                o = pose.orientation
                o.w, o.x, o.y, o.z = q
            ok, reply = node.request('/world/aksa_forest/set_pose_vector', request, Pose_V,
                                     Boolean, 2000)
        else:
            request = WorldControl(pause=True, multi_step=value)
            ok, reply = node.request('/world/aksa_forest/control', request, WorldControl,
                                     Boolean, 2000)
        pipe.send(bool(ok and reply.data))


class Simulator:
    """A paused headless Gazebo server that renders one scene at a time."""

    def __init__(self, world_path, models_dirs, log_path):
        # The child comes first: if it cannot start, no server is left behind.
        self.commands, child = mp.get_context('spawn').Pipe()
        self.child = mp.get_context('spawn').Process(
            target=command_process, args=(child,), daemon=True)
        self.child.start()
        rootfs = os.path.join(PX4_DIR, 'build', 'px4_sitl_default', 'rootfs')
        shell = (f'. {rootfs}/gz_env.sh && export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:'
                 f'{":".join(models_dirs)} && exec gz sim -s --verbose=1 {world_path}')
        self.log = open(log_path, 'w')
        self.server = subprocess.Popen(['bash', '-c', shell], cwd=rootfs, stdout=self.log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
        self.frames = queue.Queue()
        self.half = {}
        self.lock = threading.Lock()
        self.steps = 0

    def connect(self, node, timeout=240.0):
        """Subscribe and step until the first frames arrive (the forest takes a while)."""
        node.subscribe(GzImage, CAMERA_TOPICS['rgb_camera'], lambda m: self._on('rgb', m))
        node.subscribe(GzImage, CAMERA_TOPICS['thermal_camera'],
                       lambda m: self._on('thermal', m))
        end = time.time() + timeout
        while time.time() < end:
            if self.server.poll() is not None:
                raise RuntimeError(f'Gazebo exited; see {self.log.name}')
            if self._request('step', STEPS_PER_RENDER):
                self.steps += STEPS_PER_RENDER
                try:
                    self.frames.get(timeout=5.0)
                    return
                except queue.Empty:
                    pass
            else:
                time.sleep(1.0)
        raise RuntimeError(f'No camera frames after {timeout:.0f} s; see {self.log.name}')

    def _on(self, kind, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        dtype, shape = (np.uint8, (msg.height, msg.width, 3)) if kind == 'rgb' \
            else (np.uint16, (msg.height, msg.width))
        image = np.frombuffer(msg.data, dtype).reshape(shape).copy()
        with self.lock:
            pair = self.half.setdefault(round(stamp, 4), {})
            pair[kind] = image
            if len(pair) == 2:
                self.frames.put((stamp, pair['rgb'], pair['thermal']))
                self.half = {t: p for t, p in self.half.items() if t > stamp}

    def _request(self, kind, value):
        self.commands.send((kind, value))
        if not self.commands.poll(10.0):
            raise RuntimeError('the Gazebo command process stopped answering')
        return self.commands.recv()

    def render(self, poses):
        """Move models to [(name, position, quaternion)] and return the (rgb, thermal) after."""
        if not self._request('poses', poses):
            raise RuntimeError('set_pose_vector failed')
        earliest = (self.steps + STEPS_PER_RENDER * 0.75) * STEP_S
        if not self._request('step', STEPS_PER_RENDER):
            raise RuntimeError('world control failed')
        self.steps += STEPS_PER_RENDER
        while True:
            try:
                stamp, rgb, thermal = self.frames.get(timeout=30.0)
            except queue.Empty:
                raise RuntimeError('no frame for the new scene')
            if stamp >= earliest:
                return rgb, thermal

    def close(self):
        self.child.terminate()
        for sig, wait in ((signal.SIGINT, 15), (signal.SIGKILL, 5)):
            if self.server.poll() is not None:
                break
            os.killpg(self.server.pid, sig)
            try:
                self.server.wait(wait)
            except subprocess.TimeoutExpired:
                pass
        self.log.close()


def random_view(rng, world):
    """Camera position, quaternion and attitude for a new scene."""
    height = rng.uniform(32.0, 52.0)
    if rng.random() < 0.2:     # banked, as in the turns
        roll = math.radians(rng.uniform(-35.0, 35.0))
    else:
        roll = math.radians(max(-20.0, min(20.0, rng.gauss(0.0, 6.0))))
    pitch = math.radians(max(-15.0, min(15.0, rng.gauss(0.0, 5.0))))
    q = camera_quaternion(roll, pitch, rng.uniform(-math.pi, math.pi))
    rotation = geometry.quaternion_matrix(q)
    # Aim some scenes so that a warm rock is certainly in the picture.
    if world.warm_rocks and rng.random() < 0.3:
        rock = rng.choice(world.warm_rocks)
        x, y = rock['x'], rock['y']
    else:
        x, y = rng.uniform(*forest.AREA_X), rng.uniform(*forest.AREA_Y)
    while True:
        ray = geometry.pixel_ray(rng.uniform(80, 560), rng.uniform(80, 400), *THERMAL_SIZE,
                                 rotation)
        if ray[2] < -math.cos(math.radians(50)):
            break
    ground = world.terrain.height(x, y)
    distance = (height - ground) / -ray[2]
    position = np.array([x, y, ground]) - distance * ray
    return position, q, rotation, math.degrees(roll), math.degrees(pitch)


def place_targets(rng, world, position, rotation, humans, animals):
    """Put some entities on free ground inside the view; return {name: (x, y, z, yaw)}."""
    chosen = []
    for kind, count in (('human', humans), ('animal', animals)):
        pool = [n for n, (k, _) in world.entities.items() if k == kind]
        chosen += rng.sample(pool, min(count, len(pool)))
    placed = {}
    for name in chosen:
        for _ in range(60):
            ray = geometry.pixel_ray(rng.uniform(25, 615), rng.uniform(25, 455), *THERMAL_SIZE,
                                     rotation)
            ground = geometry.intersect_terrain(position, ray, world.terrain.height,
                                                max_off_nadir=math.radians(52))
            if ground is None:
                continue
            x, y = float(ground[0][0]), float(ground[0][1])
            if any(math.hypot(x - ox, y - oy) < r for ox, oy, r in world.obstacles):
                continue
            if any(math.hypot(x - p[0], y - p[1]) < 6.0 for p in placed.values()):
                continue
            placed[name] = (x, y, world.terrain.height(x, y), rng.uniform(-math.pi, math.pi))
            break
    return placed


def label_candidates(found, thermal, empty, placed, match_m=4.0):
    """
    Yield (candidate, entity name or None, distance) for every candidate whose label is certain.

    thermal shows the scene, empty the same view without the entities.
    """
    hot = thermal > THRESHOLD_K * 100
    stays = hot & (empty > THRESHOLD_K * 100)
    for c in found:
        left, top, width, height = c.box
        window = (slice(top, top + height), slice(left, left + width))
        kept = stays[window].sum() / max(hot[window].sum(), 1)
        if kept <= 0.2:
            near = sorted((math.hypot(c.east - p[0], c.north - p[1]), n)
                          for n, p in placed.items())
            if near and near[0][0] <= match_m:
                yield c, near[0][1], near[0][0]
                continue
            yield c, '', None      # a vanished region with no entity near it
        elif kept >= 0.8:
            yield c, None, None
        else:
            yield c, '', None      # partly rock, partly entity


def render_world(args, split, world, sim, scenes, rng, samples, stats):
    parked = [(name, (2000.0 + 8 * i, 2000.0, 0.0), (1.0, 0.0, 0.0, 0.0))
              for i, name in enumerate(world.entities)]
    out_of_view = {name: pose for name, pose, _ in parked}
    started = time.time()
    seed = os.path.basename(world.path).split('_')[1]
    for scene in range(scenes):
        position, q, rotation, roll, pitch = random_view(rng, world)
        placed = place_targets(rng, world, position, rotation, args.humans, args.animals)
        camera = (CAMERA, tuple(float(v) for v in position), q)
        poses = [camera]
        for name in world.entities:
            if name in placed:
                x, y, z, yaw = placed[name]
                poses.append((name, (x, y, z), axis_quaternion(2, yaw)))
            else:
                poses.append((name, out_of_view[name], (1.0, 0.0, 0.0, 0.0)))
        rgb, thermal = sim.render(poses)
        _, empty = sim.render([camera] + parked)
        found = find_candidates(thermal, position, rotation, world.terrain.height,
                                threshold_k=THRESHOLD_K)
        stats['placed'] += len(placed)
        seen = set()
        for index, (c, name, error) in enumerate(
                label_candidates(found, thermal, empty, placed)):
            if name == '':
                stats['unsure'] += 1
                continue
            kind, model = world.entities[name] if name else ('other', 'warm_rock')
            picture, corner = rgb_crop(rgb, thermal.shape[1], c.box)
            file = f'{split}/{kind}/{seed}_{scene:05d}_{index}.png'
            cv2.imwrite(os.path.join(args.out, file), picture[..., ::-1])
            scale = rgb.shape[1] / thermal.shape[1]
            samples.write(json.dumps({
                'file': file, 'split': split, 'label': kind, 'model': model, 'world': seed,
                'scene': scene, 'pixels': c.pixels, 'area_m2': round(c.area_m2, 3),
                'max_k': round(c.max_k, 1), 'distance_m': round(c.distance, 1),
                'off_nadir_deg': round(math.degrees(c.off_nadir), 1),
                'roll_deg': round(roll, 1), 'pitch_deg': round(pitch, 1),
                'camera_height_m': round(float(position[2]), 1),
                'error_m': None if error is None else round(error, 2),
                # box of the hot (visible) part inside the crop, [left, top, width, height]
                'box': [int(scale * c.box[0] - corner[0]), int(scale * c.box[1] - corner[1]),
                        int(scale * c.box[2]), int(scale * c.box[3])]}) + '\n')
            stats[f'{split} {kind}'] += 1
            if name:
                seen.add(name)
                stats.setdefault('errors', []).append(error)
        stats['seen'] += len(seen)
        if (scene + 1) % 25 == 0 or scene + 1 == scenes:
            samples.flush()
            counts = ', '.join(f"{k} {stats[f'{split} {k}']}"
                               for k in ('human', 'animal', 'other'))
            print(f'  {split} {seed}: scene {scene + 1}/{scenes}, '
                  f'{(scene + 1) / (time.time() - started):.1f} scenes/s, {counts}', flush=True)


def main():
    ap = argparse.ArgumentParser(description='Render a labelled human/animal/other crop set.')
    ap.add_argument('out')
    ap.add_argument('--scenes', type=int, default=600,
                    help='scenes per training world; val gets a quarter, test half')
    ap.add_argument('--humans', type=int, default=4, help='people placed per scene')
    ap.add_argument('--animals', type=int, default=3, help='animals placed per scene')
    ap.add_argument('--copies', type=int, default=2, help='copies of each model per world')
    ap.add_argument('--test-only', nargs='*', default=list(TEST_ONLY), metavar='MODEL',
                    help='models kept out of train and val (default: %(default)s)')
    ap.add_argument('--splits', nargs='*', default=list(WORLDS), choices=list(WORLDS))
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--camera-sdf', default=os.path.join(
        PX4_DIR, 'Tools', 'simulation', 'gz', 'models', 'rc_cessna', 'model.sdf'))
    args = ap.parse_args()

    models = [('human', s) for s in forest.HUMANS] + [('animal', s) for s in forest.ANIMALS]
    unknown = set(args.test_only) - {s['model'] for _, s in models}
    if unknown:
        ap.error(f'unknown model(s) {sorted(unknown)}')
    if os.path.isdir(args.out) and os.listdir(args.out):
        ap.error(f'{args.out} is not empty')
    args.out = os.path.abspath(args.out)
    work = args.out.rstrip('/') + '_worlds'
    os.makedirs(os.path.join(work, 'models'), exist_ok=True)
    for split in args.splits:
        for label in ('human', 'animal', 'other'):
            os.makedirs(os.path.join(args.out, split, label), exist_ok=True)
    models_dirs = [os.path.join(work, 'models'),
                   os.path.join(get_package_share_directory('aksa_bringup'), 'models')]
    sensors = camera_sensors(args.camera_sdf)
    stats = collections.Counter()
    from gz.transport13 import Node as GzNode

    with open(os.path.join(args.out, 'samples.jsonl'), 'w') as samples:
        for split in args.splits:
            pool = [(k, s) for k, s in models
                    if split == 'test' or s['model'] not in args.test_only]
            for world_seed, warm_rocks in WORLDS[split]:
                print(f'{split}: building world {world_seed}', flush=True)
                world = World(work, world_seed, warm_rocks, pool, args.copies, sensors)
                sim = Simulator(world.path, models_dirs,
                                os.path.join(work, f'gazebo_s{world_seed}.log'))
                node = GzNode()
                try:
                    sim.connect(node)
                    render_world(args, split, world, sim,
                                 max(1, round(args.scenes * SCENE_SHARE[split])),
                                 random.Random(f'{args.seed}/{world_seed}'), samples, stats)
                finally:
                    for topic in CAMERA_TOPICS.values():
                        node.unsubscribe(topic)
                    sim.close()

    errors = stats.pop('errors', [])
    meta = {'arguments': vars(args), 'worlds': {s: WORLDS[s] for s in args.splits},
            'counts': dict(stats),
            'match_error_m': {'median': float(np.median(errors)),
                              'p90': float(np.percentile(errors, 90))} if errors else None}
    with open(os.path.join(args.out, 'meta.json'), 'w') as f:
        json.dump(meta, f, indent=1)
    print(json.dumps(meta['counts'], indent=1))
    print(f"placed {stats['placed']}, gave a crop {stats['seen']}, unsure regions "
          f"{stats['unsure']}, match error {meta['match_error_m']}")


if __name__ == '__main__':
    main()
