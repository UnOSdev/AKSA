"""Map tiles from disk only (never from the network while the window runs: a slow fetch would block the Qt
timer that also pumps ROS, and distort command response times). Fetch them beforehand with
`ros2 run aksa_ground_station fetch_tiles`."""
from collections import OrderedDict

from PyQt5.QtGui import QPixmap

from aksa_ground_station.geo import tile_dir


class TileCache:
    def __init__(self, directory=None, capacity=256):
        self.directory = directory or tile_dir()
        self.capacity = capacity
        self.revision = 0                 # changes when a new tile appears, so a cached picture is redrawn
        self.pixmaps = OrderedDict()      # (z, x, y) -> QPixmap or None (not on disk)

    def get(self, zoom, x, y):
        key = (zoom, x, y)
        if key in self.pixmaps:
            self.pixmaps.move_to_end(key)
            return self.pixmaps[key]
        path = self.directory / str(zoom) / str(x) / f"{y}.png"
        pixmap = QPixmap(str(path)) if path.is_file() else None
        if pixmap is not None and pixmap.isNull():
            pixmap = None
        self.pixmaps[key] = pixmap
        if pixmap is not None:
            self.revision += 1
        if len(self.pixmaps) > self.capacity:
            self.pixmaps.popitem(last=False)
        return pixmap
