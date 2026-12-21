"""Tracker: ids of targets that leave the view and come back."""
from collections import namedtuple

import numpy as np
from aksa_perception.tracker import Tracker

Candidate = namedtuple('Candidate', 'east north area_m2 off_nadir')
HUMAN, ANIMAL = np.array([0.9, 0.05, 0.05]), np.array([0.05, 0.9, 0.05])
LABELS = ('human', 'animal', 'other')


def decide(evidence):
    mean = np.mean(np.asarray(evidence), axis=0)
    best = int(np.argmax(mean))
    return LABELS[best], float(mean[best])


def see(tracker, t, east, north, evidence=HUMAN):
    return tracker.update(t, [(Candidate(east, north, 1.0, 0.0), evidence, None)])[0]


def watch(tracker, t0, east, north, evidence=HUMAN, frames=6, step=0.2):
    for k in range(frames):
        track = see(tracker, t0 + k * step, east, north, evidence)
    return track, t0 + (frames - 1) * step


def test_same_place_keeps_id():
    tracker = Tracker(decide=decide)
    first, t = watch(tracker, 0.0, 10.0, 10.0)
    again, _ = watch(tracker, t + 20.0, 11.0, 10.0)
    assert first.id == again.id and tracker.retaken == 0   # the ordinary gate handled it


def test_walked_away_takes_id_back():
    tracker = Tracker(decide=decide)
    first, t = watch(tracker, 0.0, 10.0, 10.0)
    again, _ = watch(tracker, t + 15.0, 10.0, 28.0)         # 18 m in 15 s: a person at 1.2 m/s
    assert again.id == first.id and tracker.retaken == 1
    assert len(tracker.tracks) == 1 and again.hits >= 11


def test_too_far_is_new_target():
    tracker = Tracker(decide=decide)
    first, t = watch(tracker, 0.0, 10.0, 10.0)
    other, _ = watch(tracker, t + 5.0, 10.0, 60.0)          # 50 m in 5 s: no person does that
    assert other.id != first.id and tracker.retaken == 0


def test_long_gap_is_new_target():
    tracker = Tracker(decide=decide)
    first, t = watch(tracker, 0.0, 10.0, 10.0)
    again, _ = watch(tracker, t + 40.0, 10.0, 16.0)         # close, but gone for 40 s: not the same
    assert again.id != first.id and tracker.retaken == 0


def test_other_class_is_new_target():
    tracker = Tracker(decide=decide)
    first, t = watch(tracker, 0.0, 10.0, 10.0, HUMAN)
    other, _ = watch(tracker, t + 5.0, 12.0, 16.0, ANIMAL)
    assert other.id != first.id


def test_two_equally_close_candidates_stay_separate():
    tracker = Tracker(decide=decide)
    a, t = watch(tracker, 0.0, 0.0, 10.0)
    b, t = watch(tracker, t + 0.2, 0.0, -10.0)
    new, _ = watch(tracker, t + 8.0, 0.0, 0.5)               # same distance to both
    assert new.id not in (a.id, b.id) and tracker.retaken == 0


def test_in_view_target_is_not_taken():
    tracker = Tracker(decide=decide)
    first = None
    for k in range(10):                                      # A stays in view, B appears nearby
        sightings = [(Candidate(0.0, 0.0, 1.0, 0.0), HUMAN, None)]
        if k >= 2:
            sightings.append((Candidate(8.0, 0.0, 1.0, 0.0), HUMAN, None))
        tracks = tracker.update(k * 0.2, sightings)
        first = first or tracks[0]
    assert len({t.id for t in tracker.tracks}) == 2 and tracker.retaken == 0


def test_without_decide_nothing_changes():
    tracker = Tracker()
    first, t = watch(tracker, 0.0, 10.0, 10.0)
    again, _ = watch(tracker, t + 15.0, 10.0, 28.0)
    assert again.id != first.id
