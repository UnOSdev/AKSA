"""Join the sightings of many frames into targets on the ground."""
import collections
import dataclasses
import itertools
import math
import statistics


@dataclasses.dataclass
class Track:
    id: int
    hits: int = 0
    last_seen: float = 0.0
    confirmed: bool = False
    east: float = 0.0
    north: float = 0.0
    recent: collections.deque = dataclasses.field(
        default_factory=lambda: collections.deque(maxlen=3))    # (east, north)
    evidence: collections.deque = dataclasses.field(
        default_factory=lambda: collections.deque(maxlen=100))
    best_view: float = -math.inf
    thumbnail: object = None
    reported_at: float = -math.inf
    reported_hits: int = 0

    def add(self, stamp, candidate, evidence, thumbnail):
        # Median of the latest sightings: averaging over longer was less accurate in flight
        # (targets walk, and old views are slanted), and one stray sighting is ignored.
        self.recent.append((candidate.east, candidate.north))
        self.east = statistics.median(e for e, _ in self.recent)
        self.north = statistics.median(n for _, n in self.recent)
        self.evidence.append(evidence)
        self.hits += 1
        self.last_seen = stamp
        # for the picture prefer a large view from nearly straight above
        score = candidate.area_m2 * max(math.cos(candidate.off_nadir), 0.1) ** 4
        if thumbnail is not None and score > self.best_view:
            self.best_view, self.thumbnail = score, thumbnail


class Tracker:
    """
    Nearest-neighbour tracking in ground coordinates.

    A track is confirmed after min_hits sightings. Unconfirmed tracks are dropped after
    tentative_timeout seconds without a sighting. Confirmed ones are remembered for `memory`
    seconds, so that seeing a target again at the same place keeps its id.
    """

    def __init__(self, gate=4.0, min_hits=5, tentative_timeout=2.0, memory=60.0,
                 decide=None, max_speeds=None, max_reach=25.0, ambiguity=1.5, lost_after=1.0, max_gap=20.0):
        # Taking back an id: when a NEW track reaches min_hits, it takes over a confirmed track that
        # is out of view (not seen for lost_after s) if both have the same label (decide(evidence)
        # -> label) and the new one lies within gate + max_speeds[label] * time away (at most
        # max_reach) of where the old one vanished. If a second candidate is nearly as close
        # (ambiguity x the distance), the two cannot be told apart and the track keeps its new id.
        self.decide = decide
        self.max_speeds = max_speeds or {'human': 1.5, 'animal': 3.5}
        self.max_gap = max_gap    # s: only tracks out of view for at most this long can be taken back
        self.max_reach = max_reach
        self.ambiguity = ambiguity
        self.lost_after = lost_after
        self.retaken = 0          # how many ids were taken back, for the logs
        self.gate = gate
        self.min_hits = min_hits
        self.tentative_timeout = tentative_timeout
        self.memory = memory
        self.tracks = []
        self._ids = itertools.count(1)

    def update(self, stamp, sightings):
        """Add one frame's [(candidate, evidence, thumbnail)]; return the tracks that were hit."""
        self.tracks = [
            t for t in self.tracks
            if stamp - t.last_seen <= (self.memory if t.confirmed else self.tentative_timeout)]
        pairs = sorted(
            (math.hypot(c.east - t.east, c.north - t.north), i, j)
            for i, (c, _, _) in enumerate(sightings) for j, t in enumerate(self.tracks))
        matched, used = {}, set()
        for distance, i, j in pairs:
            if distance <= self.gate and i not in matched and j not in used:
                matched[i] = self.tracks[j]
                used.add(j)
        hit = []
        for i, (candidate, evidence, thumbnail) in enumerate(sightings):
            track = matched.get(i)
            if track is None:
                track = Track(next(self._ids))
                self.tracks.append(track)
            track.add(stamp, candidate, evidence, thumbnail)
            if not track.confirmed and track.hits >= self.min_hits:
                track.confirmed = True
                track = self._take_back_id(stamp, track)
            hit.append(track)
        return hit

    def _take_back_id(self, stamp, new):
        """Return the old track `new` continues (after merging into it), or `new` itself."""
        if self.decide is None:
            return new
        label = self.decide(new.evidence)[0]
        found = []
        for old in self.tracks:
            if (old is new or not old.confirmed or stamp - old.last_seen < self.lost_after
                    or stamp - old.last_seen > self.max_gap):
                continue
            if self.decide(old.evidence)[0] != label:
                continue
            distance = math.hypot(new.east - old.east, new.north - old.north)
            if distance <= min(self.gate + self.max_speeds.get(label, 0.0) * (stamp - old.last_seen),
                               self.max_reach):
                found.append((distance, old))
        if not found:
            return new
        found.sort(key=lambda f: f[0])
        if len(found) > 1 and found[1][0] < self.ambiguity * max(found[0][0], 1.0):
            return new
        old = found[0][1]
        old.recent = new.recent
        old.east, old.north = new.east, new.north
        old.evidence.extend(new.evidence)
        old.hits += new.hits
        old.last_seen = new.last_seen
        if new.best_view > old.best_view:
            old.best_view, old.thumbnail = new.best_view, new.thumbnail
        self.tracks.remove(new)
        self.retaken += 1
        return old

    def due_reports(self, stamp, period, quiet):
        """
        Return the confirmed tracks to report now, and mark them as reported.

        A track in view is reported when confirmed and then every `period` seconds. Once it has
        not been seen for `quiet` seconds, it gets one closing report if it was seen again
        after its last one, so that the final label rests on all the sightings.
        """
        due = []
        for t in self.tracks:
            if not t.confirmed or t.hits == t.reported_hits:
                continue
            in_view = t.last_seen == stamp and stamp - t.reported_at >= period
            if in_view or stamp - t.last_seen >= quiet:
                t.reported_at, t.reported_hits = stamp, t.hits
                due.append(t)
        return due
