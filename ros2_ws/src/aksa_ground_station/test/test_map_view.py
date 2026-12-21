"""MapView without ROS: coordinates, drawing an area with the mouse, picking a target (offscreen Qt)."""
import os
from types import SimpleNamespace

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest  # noqa: E402
from PyQt5.QtCore import QPoint, QPointF, Qt  # noqa: E402
from PyQt5.QtTest import QTest  # noqa: E402
from PyQt5.QtWidgets import QApplication  # noqa: E402

from aksa_ground_station.map_view import MapView, nice_step  # noqa: E402


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


def stub_link(targets=()):
    return SimpleNamespace(status=None, targets={t.id: t for t in targets}, path=[], predicted=[], trail=[],
                           waypoint=None, plane=None, plane_heading=None, connected=False, view_centre=None,
                           footprint_now=lambda: [], follow_now=lambda: None)


def make(app, link=None):
    view = MapView(link or stub_link())
    view.resize(800, 600)
    view.show()
    return view


def test_screen_and_world_agree(app):
    view = make(app)
    for north, east in ((100, -150), (400, 150), (0, 0), (250.5, 12.25)):
        back = view.to_world(view.to_screen(north, east))
        assert abs(back[0] - north) < 1e-6 and abs(back[1] - east) < 1e-6
    assert view.to_screen(300, 0).y() < view.to_screen(200, 0).y()      # north is up
    assert view.to_screen(200, 50).x() > view.to_screen(200, 0).x()     # east is right
    assert nice_step(1 / 1.6) in (50, 100)


def test_drawing_an_area(app):
    view = make(app)
    events = []
    view.draftChanged.connect(lambda corners, closed: events.append((list(corners), closed)))
    view.start_drawing()
    corners = [(150, -100), (350, -100), (350, 100), (150, 100)]
    for north, east in corners:
        p = view.to_screen(north, east)
        QTest.mouseClick(view, Qt.LeftButton, Qt.NoModifier, QPoint(int(p.x()), int(p.y())))
    assert len(view.draft) == 4 and not view.draft_closed
    assert abs(view.draft[2][0] - 350) < 1.0 and abs(view.draft[2][1] - 100) < 1.0
    QTest.mouseClick(view, Qt.RightButton, Qt.NoModifier, QPoint(10, 10))       # undo the last corner
    assert len(view.draft) == 3
    p = view.to_screen(350, 100)
    QTest.mouseClick(view, Qt.LeftButton, Qt.NoModifier, QPoint(int(p.x()), int(p.y())))
    assert len(view.draft) == 4
    first = view.to_screen(*view.draft[0])
    QTest.mouseClick(view, Qt.LeftButton, Qt.NoModifier, QPoint(int(first.x()) + 3, int(first.y()) - 2))
    assert view.draft_closed and events[-1][1] is True and len(events[-1][0]) == 4
    view.clear_draft()
    assert view.draft == [] and not view.draw_mode


def test_escape_cancels_drawing(app):
    view = make(app)
    view.start_drawing()
    QTest.mouseClick(view, Qt.LeftButton, Qt.NoModifier, QPoint(100, 100))
    QTest.keyClick(view, Qt.Key_Escape)
    assert not view.draw_mode and view.draft == []


def test_pick_a_target_and_paint(app):
    target = SimpleNamespace(id=5, label="human", north=250.0, east=20.0, confidence=1.0, hits=9,
                             thumbnail=b"", age=lambda now=None: 1.0)
    link = stub_link([target])
    link.plane, link.plane_heading, link.trail = (200.0, 0.0, 40.0), 0.5, [(190.0, -5.0), (200.0, 0.0)]
    view = make(app, link)
    picked = []
    view.targetSelected.connect(picked.append)
    p = view.to_screen(250.0, 20.0)
    QTest.mouseClick(view, Qt.LeftButton, Qt.NoModifier, QPoint(int(p.x()) + 4, int(p.y()) + 3))
    assert picked == [5] and view.selected == 5
    assert view.grab().toImage().width() == 800                  # painting everything does not raise
    view.wheelEvent  # exists
    before = view.scale
    QTest.mouseClick(view, Qt.LeftButton, Qt.NoModifier, QPoint(10, 10))      # empty: starts a drag, selects nothing
    assert before == view.scale


def test_background_tiles_are_placed_by_real_coordinates_and_toggle(app, tmp_path):
    """A tile whose picture is one flat colour: the pixel at the tile's centre must be that colour, a pixel far
    outside must stay dark, and the toggle must remove it. Uses a made-up tile folder, not the real map."""
    from PyQt5.QtGui import QColor, QImage

    from aksa_ground_station import geo
    from aksa_ground_station.tile_cache import TileCache

    site = geo.get_site()
    view = make(app)
    view.set_site(site)
    zoom = geo.zoom_for(1.0 / view.scale, site.home_lat)
    lat, lon = geo.local_to_geo(site, 250.0, 0.0)                       # the middle of the search area
    x, y = (int(v) for v in geo.tile_of(lat, lon, zoom))
    folder = tmp_path / str(zoom) / str(x)
    folder.mkdir(parents=True)
    tile = QImage(256, 256, QImage.Format_RGB32)
    tile.fill(QColor(200, 30, 200))
    assert tile.save(str(folder / f"{y}.png"))
    view.tiles = TileCache(tmp_path)
    view.show_background = True
    view.set_brightness(1.0)                                            # the exact colour, no dimming
    picture = view.grab().toImage()
    centre = view.to_screen(263.0, 9.0)                                 # off the grid lines (N 250, E 0)
    pixel = picture.pixelColor(int(centre.x()), int(centre.y()))
    assert pixel.red() > 150 and pixel.green() < 120 and pixel.blue() > 150           # the tile's colour
    assert picture.pixelColor(2, 2).red() < 100                                        # outside the tile: dark
    view.set_brightness(0.4)                                            # the default look: dimmer, same place
    dim = view.grab().toImage().pixelColor(int(centre.x()), int(centre.y()))
    assert dim.red() < pixel.red() - 40 and dim.red() > 50
    view.show_background = False
    off = view.grab().toImage().pixelColor(int(centre.x()), int(centre.y()))
    assert not (off.red() > 150 and off.green() < 120)


def test_no_site_means_no_background_and_no_crash(app):
    view = make(app)
    assert view.site is None and view.geo_of(10, 10) is None
    view.grab()
