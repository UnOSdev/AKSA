"""The operator's map: a top-down view drawn with Qt (north up, east right, metres).

Shows the active search area, the planned path, the plane with its track, the camera footprint,
the detected targets and the FOLLOW orbit. In draw mode, clicks add the corners of a new search
area. Everything it draws is read from a GroundLink, so it has no ROS code of its own.
"""
import math
import time

from PyQt5.QtCore import QPointF, QRectF, Qt, pyqtSignal
from PyQt5.QtGui import QBrush, QColor, QFont, QPainter, QPen, QPixmap, QPolygonF
from PyQt5.QtWidgets import QWidget

from aksa_ground_station import geo
from aksa_ground_station.tile_cache import TileCache

HUMAN_COLOUR = QColor(255, 70, 70)
ANIMAL_COLOUR = QColor(255, 200, 30)
CLOSE_PIXELS = 14       # a click this near the first corner closes the polygon
PICK_PIXELS = 16        # a click this near a target selects it
DEFAULT_VIEW = (100.0, 400.0, -150.0, 150.0)    # the default search area: north min/max, east min/max


def nice_step(metres_per_pixel):
    """Grid spacing (m) that keeps lines about 80 px apart."""
    target = metres_per_pixel * 80
    for step in (5, 10, 20, 25, 50, 100, 200, 250, 500, 1000):
        if step >= target:
            return step
    return 2000


class MapView(QWidget):
    targetSelected = pyqtSignal(int)        # target id, or 0 for none
    draftChanged = pyqtSignal(list, bool)   # corners (north, east), closed?

    def __init__(self, link, parent=None):
        super().__init__(parent)
        self.link = link
        self.setMinimumSize(480, 420)
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.StrongFocus)
        self.scale = 1.6                    # pixels per metre
        self.centre = ((DEFAULT_VIEW[0] + DEFAULT_VIEW[1]) / 2, (DEFAULT_VIEW[2] + DEFAULT_VIEW[3]) / 2)
        self.draw_mode = False
        self.draft = []                     # corners being drawn
        self.draft_closed = False
        self.selected = 0
        self.max_age = None                 # seconds: hide targets not seen for longer (None = show all)
        self._drag = None
        self._cursor = None
        self.site = None                    # geo.Site: where the spawn point lies on the real Earth
        self.show_background = True
        self.brightness = 0.5               # 0..1: how strongly the map tiles show over the dark background
        self.tiles = TileCache()
        self._background, self._background_key = None, None
        self._user_moved = False            # once the operator pans or zooms, a resize no longer re-fits

    # --- coordinates --------------------------------------------------------------------------
    def to_screen(self, north, east):
        return QPointF(self.width() / 2 + (east - self.centre[1]) * self.scale,
                       self.height() / 2 - (north - self.centre[0]) * self.scale)

    def to_world(self, point):
        return (self.centre[0] - (point.y() - self.height() / 2) / self.scale,
                self.centre[1] + (point.x() - self.width() / 2) / self.scale)

    def fit(self, bounds=None):
        """Show the whole search area (or the given north/east bounds) with a margin."""
        if bounds is None:
            polygon = [(p.x, p.y) for p in self.link.status.polygon] if self.link.status else []
            if polygon:
                norths, easts = [p[0] for p in polygon], [p[1] for p in polygon]
                bounds = (min(norths), max(norths), min(easts), max(easts))
            else:
                bounds = DEFAULT_VIEW
        self._user_moved = False
        n0, n1, e0, e1 = bounds
        self.centre = ((n0 + n1) / 2, (e0 + e1) / 2)
        self.scale = max(0.2, min(self.width() / max(e1 - e0 + 120, 1), self.height() / max(n1 - n0 + 120, 1)))
        self.update()

    def resizeEvent(self, event):
        if not self._user_moved:
            self.fit(DEFAULT_VIEW)
        super().resizeEvent(event)

    # --- drawing the area ---------------------------------------------------------------------
    def start_drawing(self):
        self.draw_mode, self.draft, self.draft_closed = True, [], False
        self.setCursor(Qt.CrossCursor)
        self.draftChanged.emit([], False)
        self.update()

    def clear_draft(self):
        self.draw_mode, self.draft, self.draft_closed = False, [], False
        self.setCursor(Qt.ArrowCursor)
        self.draftChanged.emit([], False)
        self.update()

    def mousePressEvent(self, event):
        self.setFocus()
        if self.draw_mode and not self.draft_closed:
            if event.button() == Qt.LeftButton:
                if (len(self.draft) >= 3 and
                        (self.to_screen(*self.draft[0]) - event.pos()).manhattanLength() <= CLOSE_PIXELS):
                    self.draft_closed = True
                    self.setCursor(Qt.ArrowCursor)
                else:
                    self.draft.append(tuple(round(c, 1) for c in self.to_world(event.pos())))
                self.draftChanged.emit(list(self.draft), self.draft_closed)
                self.update()
                return
            if event.button() == Qt.RightButton:
                if self.draft:
                    self.draft.pop()
                    self.draftChanged.emit(list(self.draft), False)
                    self.update()
                return
        if event.button() == Qt.LeftButton:
            picked = self.target_at(event.pos())
            if picked:
                self.select(picked)
                return
            self._drag = (event.pos(), self.centre)
            self._user_moved = True

    def mouseMoveEvent(self, event):
        self._cursor = event.pos()
        if self._drag is not None:
            start, centre = self._drag
            self.centre = (centre[0] + (event.pos().y() - start.y()) / self.scale,
                           centre[1] - (event.pos().x() - start.x()) / self.scale)
        self.update()

    def mouseReleaseEvent(self, event):
        self._drag = None

    def wheelEvent(self, event):
        self._user_moved = True
        before = self.to_world(event.pos())
        self.scale = max(0.2, min(12.0, self.scale * (1.15 ** (event.angleDelta().y() / 120.0))))
        after = self.to_world(event.pos())      # keep the point under the mouse where it is
        self.centre = (self.centre[0] + before[0] - after[0], self.centre[1] + before[1] - after[1])
        self.update()

    def keyPressEvent(self, event):
        if event.key() == Qt.Key_Escape and self.draw_mode:
            self.clear_draft()
        else:
            super().keyPressEvent(event)

    def target_at(self, point):
        best, best_distance = 0, PICK_PIXELS
        for target in self.visible_targets():
            d = (self.to_screen(target.north, target.east) - point).manhattanLength()
            if d <= best_distance:
                best, best_distance = target.id, d
        return best

    def visible_targets(self):
        return [t for t in self.link.targets.values() if self.max_age is None or t.age() <= self.max_age]

    def select(self, target_id):
        self.selected = target_id
        self.targetSelected.emit(target_id)
        self.update()

    # --- painting -----------------------------------------------------------------------------
    def polygon(self, points):
        return QPolygonF([self.to_screen(n, e) for n, e in points])

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor(28, 32, 36))
        self.paint_background(p)
        self.paint_grid(p)
        status = self.link.status
        if status is not None and len(status.polygon) >= 3:
            area = [(q.x, q.y) for q in status.polygon]
            p.setPen(QPen(QColor(70, 200, 90), 2))
            p.setBrush(QBrush(QColor(70, 200, 90, 28)))
            p.drawPolygon(self.polygon(area))
        self.paint_path(p)
        self.paint_draft(p)
        self.paint_view(p)
        self.paint_follow(p)
        self.paint_targets(p)
        self.paint_plane(p)
        self.paint_overlay(p)
        self.paint_compass_and_credit(p)

    def set_brightness(self, value):
        self.brightness = min(max(value, 0.1), 1.0)
        self.update()

    def set_site(self, site):
        self.site = site
        self.update()

    def geo_of(self, north, east):
        return geo.local_to_geo(self.site, north, east) if self.site is not None else None

    def paint_background(self, p):
        """Topographic map tiles behind everything (only those on disk; missing ones stay dark).

        The picture is rendered once per view (centre, scale, size) and reused: repainting every tile with
        smooth scaling on each mouse move and each 5 Hz refresh used up a core while zooming."""
        if self.site is None or not self.show_background:
            return
        def view_key():
            return (round(self.scale, 6), round(self.centre[0], 3), round(self.centre[1], 3), self.width(),
                    self.height(), self.site.name, id(self.tiles), self.tiles.revision, round(self.brightness, 3))
        if view_key() != self._background_key:
            self._background = self.render_background()
            self._background_key = view_key()          # after rendering: loading tiles changes the revision
        if self._background is not None:
            p.drawPixmap(0, 0, self._background)

    def render_background(self):
        zoom = geo.zoom_for(1.0 / self.scale, self.site.home_lat)
        n_hi, e_lo = self.to_world(QPointF(0, 0))
        n_lo, e_hi = self.to_world(QPointF(self.width(), self.height()))
        corners = [self.geo_of(n, e) for n, e in ((n_lo, e_lo), (n_hi, e_hi))]
        tiles = geo.tiles_in((corners[0][0], corners[1][0]), (corners[0][1], corners[1][1]), zoom)
        if len(tiles) > 120:        # far zoomed out: not worth it
            return None
        picture = QPixmap(self.size())
        picture.fill(QColor(28, 32, 36))     # the dark base: a dimmed tile fades into it
        q = QPainter(picture)
        q.setRenderHint(QPainter.SmoothPixmapTransform)
        q.setOpacity(self.brightness)
        for x, y in tiles:
            pixmap = self.tiles.get(zoom, x, y)
            if pixmap is None:
                continue
            (lat0, lon0), (lat1, lon1) = geo.tile_corner(x, y, zoom), geo.tile_corner(x + 1, y + 1, zoom)
            top_left = self.to_screen(*geo.geo_to_local(self.site, lat0, lon0))
            bottom_right = self.to_screen(*geo.geo_to_local(self.site, lat1, lon1))
            q.drawPixmap(QRectF(top_left, bottom_right), pixmap, QRectF(pixmap.rect()))
        q.end()
        return picture

    def paint_grid(self, p):
        step = nice_step(1.0 / self.scale)
        n_hi, e_lo = self.to_world(QPointF(0, 0))
        n_lo, e_hi = self.to_world(QPointF(self.width(), self.height()))
        p.setFont(QFont("Sans", 8))
        light = self.site is not None and self.show_background and self.brightness > 0.75
        p.setPen(QPen(QColor(40, 45, 55, 110) if light else QColor(55, 62, 70), 1))
        n = math.floor(n_lo / step) * step
        while n <= n_hi:
            y = self.to_screen(n, 0).y()
            p.drawLine(QPointF(0, y), QPointF(self.width(), y))
            n += step
        e = math.floor(e_lo / step) * step
        while e <= e_hi:
            x = self.to_screen(0, e).x()
            p.drawLine(QPointF(x, 0), QPointF(x, self.height()))
            e += step
        on_map = self.site is not None and self.show_background

        def label(point, text):
            """Grid label; over the map it gets a dark backing so it stays readable."""
            if on_map:
                width = p.fontMetrics().horizontalAdvance(text) + 4
                p.fillRect(QRectF(point.x() - 2, point.y() - 11, width, 14), QColor(0, 0, 0, 150))
            p.setPen(QColor(235, 235, 235) if on_map else QColor(130, 140, 150))
            p.drawText(point, text)

        n = math.floor(n_lo / step) * step
        while n <= n_hi:
            label(QPointF(4, self.to_screen(n, 0).y() - 2), f"N {n:.0f}")
            n += step
        e = math.floor(e_lo / step) * step
        while e <= e_hi:
            label(QPointF(self.to_screen(0, e).x() + 3, self.height() - 18), f"E {e:.0f}")
            e += step
        home = self.to_screen(0, 0)          # the spawn point
        p.setPen(QPen(QColor(200, 200, 220), 2))
        p.drawLine(home + QPointF(-6, 0), home + QPointF(6, 0))
        p.drawLine(home + QPointF(0, -6), home + QPointF(0, 6))
        p.drawText(home + QPointF(8, 14), "home")

    def paint_path(self, p):
        link = self.link
        if len(link.path) >= 2:
            p.setPen(QPen(QColor(60, 140, 255, 190), 1.5))
            p.setBrush(Qt.NoBrush)
            p.drawPolyline(self.polygon(link.path))
        if len(link.predicted) >= 2:
            p.setPen(QPen(QColor(255, 150, 40, 200), 1.5, Qt.DashLine))
            p.drawPolyline(self.polygon(link.predicted))
        if len(link.trail) >= 2:
            p.setPen(QPen(QColor(255, 255, 255, 90), 1))
            p.drawPolyline(self.polygon(link.trail))
        if link.waypoint is not None:
            c = self.to_screen(*link.waypoint)
            p.setPen(QPen(QColor(255, 235, 60), 2))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(c, 6, 6)

    def paint_draft(self, p):
        if not self.draft:
            return
        orange = QColor(255, 140, 0)
        p.setPen(QPen(orange, 2))
        p.setBrush(QBrush(QColor(255, 140, 0, 40)) if self.draft_closed else Qt.NoBrush)
        points = self.polygon(self.draft)
        if self.draft_closed:
            p.drawPolygon(points)
        else:
            p.drawPolyline(points)
            if self._cursor is not None and self.draw_mode:
                p.setPen(QPen(orange, 1, Qt.DashLine))
                p.drawLine(points[len(points) - 1], QPointF(self._cursor))
        p.setFont(QFont("Sans", 9, QFont.Bold))
        for i, (n, e) in enumerate(self.draft):
            c = self.to_screen(n, e)
            p.setPen(QPen(orange, 2))
            p.setBrush(QBrush(QColor(28, 32, 36)))
            ring = 8 if (i == 0 and len(self.draft) >= 3 and not self.draft_closed) else 5
            p.drawEllipse(c, ring, ring)
            p.drawText(c + QPointF(9, -7), str(i + 1))

    def paint_view(self, p):
        footprint = self.link.footprint_now()
        if len(footprint) >= 4:
            p.setPen(QPen(QColor(60, 220, 255), 1.5))
            p.setBrush(QBrush(QColor(60, 220, 255, 30)))
            p.drawPolygon(self.polygon(footprint))
            if self.link.view_centre is not None:
                c = self.to_screen(*self.link.view_centre)
                p.setBrush(QBrush(QColor(60, 220, 255)))
                p.drawEllipse(c, 2.5, 2.5)

    def paint_follow(self, p):
        follow = self.link.follow_now()
        if follow is None:
            return
        r, g, b = follow["colour"]
        colour = QColor(int(r * 255), int(g * 255), int(b * 255))
        p.setPen(QPen(colour, 2))
        p.setBrush(Qt.NoBrush)
        if len(follow["circle"]) >= 3:
            p.drawPolyline(self.polygon(follow["circle"]))
        if len(follow["line"]) == 2:
            p.setPen(QPen(colour, 1, Qt.DashLine))
            p.drawLine(self.to_screen(*follow["line"][0]), self.to_screen(*follow["line"][1]))
        if follow["ball"] is not None:
            p.setPen(QPen(colour, 2))
            p.drawEllipse(self.to_screen(*follow["ball"]), 12, 12)

    def paint_targets(self, p):
        now = time.time()
        p.setFont(QFont("Sans", 9, QFont.Bold))
        for t in self.visible_targets():
            base = HUMAN_COLOUR if t.label == "human" else ANIMAL_COLOUR
            colour = QColor(base)
            colour.setAlpha(255 if t.age(now) < 6 else 110)     # faded: not seen lately
            c = self.to_screen(t.north, t.east)
            p.setPen(QPen(QColor(20, 20, 20), 1))
            p.setBrush(QBrush(colour))
            if t.label == "human":
                p.drawEllipse(c, 6, 6)
            else:
                p.drawRect(QRectF(c.x() - 6, c.y() - 6, 12, 12))
            p.setPen(colour)
            p.drawText(c + QPointF(9, -8), f"#{t.id}")
            if t.id == self.selected:
                p.setPen(QPen(QColor(255, 255, 255), 2))
                p.setBrush(Qt.NoBrush)
                p.drawEllipse(c, 12, 12)

    def paint_plane(self, p):
        plane = self.link.plane
        if plane is None:
            return
        c = self.to_screen(plane[0], plane[1])
        heading = self.link.plane_heading or 0.0
        p.save()
        p.translate(c)
        p.rotate(math.degrees(heading))          # 0 = north = up, clockwise
        p.setPen(QPen(QColor(255, 255, 255), 1))
        p.setBrush(QBrush(QColor(235, 60, 60)))
        p.drawPolygon(QPolygonF([QPointF(0, -12), QPointF(8, 9), QPointF(0, 5), QPointF(-8, 9)]))
        p.restore()

    def paint_overlay(self, p):
        link = self.link
        status = link.status
        lines = []
        if not link.connected:
            lines.append("NO MISSION MANAGER")
        else:
            lines.append(f"{status.state}   pass {status.pass_number}   waypoint "
                         f"{status.waypoint_index + 1}/{status.waypoint_count}")
        if link.plane is not None:
            lines.append(f"plane N {link.plane[0]:.0f}  E {link.plane[1]:.0f}  alt {link.plane[2]:.0f} m")
            where = self.geo_of(link.plane[0], link.plane[1])
            if where is not None:
                lines[-1] += f"   {where[0]:.5f} N  {where[1]:.5f} E"
        if self.site is not None and self._cursor is not None and self.rect().contains(self._cursor):
            north, east = self.to_world(QPointF(self._cursor))
            lat, lon = self.geo_of(north, east)
            lines.append(f"cursor N {north:.0f}  E {east:.0f}   {lat:.5f} N  {lon:.5f} E")
        if self.site is not None:
            lines.append(f"site: {self.site.label}")
        if self.draw_mode:
            lines.append("DRAWING: left click = corner, click the first corner to close, "
                         "right click = undo, Esc = cancel" if not self.draft_closed
                         else "area closed: apply it with the buttons")
        p.setFont(QFont("Sans", 9))
        height = 16 * len(lines) + 8
        p.fillRect(QRectF(6, 6, 520, height), QColor(0, 0, 0, 140))
        for i, text in enumerate(lines):
            p.setPen(QColor(255, 120, 120) if text.startswith("NO ") else QColor(235, 235, 235))
            p.drawText(QPointF(12, 22 + 16 * i), text)
        # scale bar
        metres = nice_step(1.0 / self.scale) * 2 if self.scale else 100
        length = metres * self.scale
        y = self.height() - 22
        x = self.width() - 20 - length
        p.setPen(QPen(QColor(220, 220, 220), 2))
        p.drawLine(QPointF(x, y), QPointF(x + length, y))
        p.setFont(QFont("Sans", 8))
        p.drawText(QPointF(x, y - 5), f"{metres:.0f} m")

    def paint_compass_and_credit(self, p):
        """North arrow top right and the map credit bottom left (the credit is required by the tile licence)."""
        centre = QPointF(self.width() - 34, 40)
        p.setPen(QPen(QColor(235, 235, 235), 2))
        p.setBrush(QBrush(QColor(235, 235, 235)))
        p.drawPolygon(QPolygonF([centre + QPointF(0, -22), centre + QPointF(-8, 8), centre + QPointF(0, 3),
                                 centre + QPointF(8, 8)]))
        p.setFont(QFont("Sans", 10, QFont.Bold))
        p.drawText(centre + QPointF(-5, 26), "N")
        if self.site is not None and self.show_background:
            p.setFont(QFont("Sans", 7))
            text = "Background: " + geo.ATTRIBUTION
            width = p.fontMetrics().horizontalAdvance(text) + 8
            p.fillRect(QRectF(0, self.height() - 14, width, 14), QColor(255, 255, 255, 190))
            p.setPen(QColor(40, 40, 40))
            p.drawText(QPointF(4, self.height() - 3), text)
