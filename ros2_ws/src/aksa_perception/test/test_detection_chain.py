import importlib.util
from pathlib import Path

from aksa_perception import geometry, views
from aksa_perception.candidates import crop, find_candidates
from aksa_perception.classifier import preprocess, YoloClassifier
from aksa_perception.tracker import Tracker
import numpy as np
from PIL import Image

PACKAGE = Path(__file__).resolve().parent.parent


def flat(x, y):
    return 0.0


def frame(*boxes):
    image = np.full((480, 640), 28600, np.uint16)
    for left, top, width, height in boxes:
        image[top:top + height, left:left + width] = 30900
    return image


def candidates(image):
    position, rotation = geometry.camera_pose_from_px4((0, 0, -40), (1, 0, 0, 0))
    return find_candidates(image, position, rotation, flat, target_height=0.0)


def test_hot_region_is_placed_and_measured():
    # 100 px right of and 50 px above the centre: east and north of the plane
    (c,) = candidates(frame((418, 188, 4, 4)))
    metres_per_pixel = 39.92 / geometry.focal_length(640)
    assert abs(c.east - 100 * metres_per_pixel) < 0.1
    assert abs(c.north - (0.05 + 50 * metres_per_pixel)) < 0.1
    assert c.pixels == 16 and abs(c.area_m2 / (16 * metres_per_pixel ** 2) - 1) < 0.1


def test_fragments_merge_but_separate_bodies_do_not():
    assert len(candidates(frame((300, 200, 3, 3), (307, 200, 3, 3)))) == 1
    assert len(candidates(frame((300, 200, 3, 3), (340, 200, 3, 3)))) == 2


def test_small_and_cut_off_regions_are_skipped():
    assert candidates(frame((300, 200, 1, 2))) == []
    assert candidates(frame((0, 200, 5, 5))) == []
    assert candidates(frame()) == []


def test_crop_pads_outside_the_image():
    out = crop(np.ones((10, 10), np.uint8), 0, 0, 4)
    assert out.shape == (4, 4) and out.sum() == 4


def test_classifier_runs_and_combines_sightings():
    classifier = YoloClassifier(str(PACKAGE / 'models'))
    assert classifier.labels == ('animal', 'human', 'other')
    noise = np.random.default_rng(0).integers(0, 256, (90, 90, 3), np.uint8)
    probabilities = classifier.observe([noise, noise[:64, :64]])
    assert probabilities.shape == (2, 3)
    assert np.allclose(probabilities.sum(axis=1), 1.0, atol=1e-5)
    assert classifier.observe([]).shape == (0, 3)
    # two unsure views as human do not outweigh one sure view as something else
    label, confidence = classifier.decide([[0.4, 0.6, 0.0], [0.4, 0.6, 0.0], [0.0, 0.0, 1.0]])
    assert label == 'human' and abs(confidence - 0.4) < 1e-9
    assert classifier.decide([[0.1, 0.2, 0.7]])[0] == 'other'


def test_node_prepares_crops_like_the_training_script(tmp_path):
    spec = importlib.util.spec_from_file_location(
        'train_classifier', PACKAGE / 'training' / 'train_classifier.py')
    training = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(training)
    picture = np.random.default_rng(1).integers(0, 256, (150, 150, 3), np.uint8)
    Image.fromarray(picture).save(tmp_path / 'crop.png')
    for size in (64, 128, 224):
        assert np.array_equal(preprocess(picture, size),
                              training.preprocess(tmp_path / 'crop.png', size))


def test_rgb_view_boxes_only_detected_people_and_animals():
    rgb = np.zeros((960, 1280, 3), np.uint8)
    box = (300, 200, 4, 4)
    for label, confirmed in (('other', True), ('human', False)):
        assert not views.rgb_view(rgb, [views.Mark(box, 1, label, 0.9, confirmed)], 640).any()
    view = views.rgb_view(rgb, [views.Mark(box, 1, 'human', 0.9, True)], 640)
    assert not rgb.any()                                 # the frame itself is left alone
    # thermal pixel (302, 202) is RGB pixel (604, 404): the box goes round it, not over it
    assert tuple(view[404, 560]) == views.LABEL_COLORS['human']
    assert not view[380:430, 580:630].any()


def test_thermal_view_outlines_hot_spots():
    image = frame((300, 200, 6, 6), (0, 100, 1, 1))      # the second is no candidate
    view = views.thermal_view(image, 300.0, [])
    outline = (view == views.HOTSPOT_COLOR).all(axis=2)
    assert view.shape == (480, 640, 3)
    assert outline[198, 299:307].all() and outline[97:105, 0:5].any()
    assert not outline[200:206, 300:306].any()           # the hot pixels stay visible
    assert not outline[300:, :].any()


def sighting(east, north):
    (c,) = candidates(frame((300, 200, 4, 4)))
    c.east, c.north = east, north
    return c, 0.3, None


def test_tracker_confirms_and_keeps_the_id():
    tracker = Tracker(gate=4.0, min_hits=3, tentative_timeout=2.0, memory=60.0)
    for i in range(3):
        (track,) = tracker.update(0.2 * i, [sighting(10.0 + 0.1 * i, 5.0)])
    assert track.confirmed and track.hits == 3
    (again,) = tracker.update(30.0, [sighting(11.0, 5.0)])
    assert again.id == track.id
    (later,) = tracker.update(120.0, [sighting(11.0, 5.0)])
    assert later.id != track.id and not later.confirmed


def test_tracker_separates_targets_and_forgets_flickers():
    tracker = Tracker(gate=4.0, min_hits=3, tentative_timeout=2.0)
    first, second = tracker.update(0.0, [sighting(0.0, 0.0), sighting(20.0, 0.0)])
    assert first.id != second.id
    (track,) = tracker.update(5.0, [sighting(0.0, 0.0)])
    assert track.id not in (first.id, second.id)


def test_reports_while_in_view_and_once_after():
    tracker = Tracker(min_hits=3)
    reports = []
    for i in range(20):            # in view from 0.0 to 3.8 s
        tracker.update(0.2 * i, [sighting(0.0, 0.0)])
        reports += [(round(0.2 * i, 1), t.hits) for t in tracker.due_reports(0.2 * i, 2.0, 1.0)]
    for i in range(20, 40):        # gone
        tracker.update(0.2 * i, [])
        reports += [(round(0.2 * i, 1), t.hits) for t in tracker.due_reports(0.2 * i, 2.0, 1.0)]
    assert reports == [(0.4, 3), (2.4, 13), (4.8, 20)]


def test_position_follows_the_target_and_ignores_one_stray_sighting():
    tracker = Tracker(min_hits=3)
    for i, east in enumerate((0.0, 0.5, 1.0, 1.5, 4.5)):
        (track,) = tracker.update(0.2 * i, [sighting(east, 0.0)])
    assert track.east == 1.5
