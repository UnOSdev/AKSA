"""Geometry helpers of tools/generate_campus_world.py (no simulator, no Gazebo)."""
import importlib.util
import math
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
sys.path.insert(0, os.path.join(HERE, "tools"))
spec = importlib.util.spec_from_file_location("campus", os.path.join(HERE, "tools", "generate_campus_world.py"))
campus = importlib.util.module_from_spec(spec)
spec.loader.exec_module(campus)

L_SHAPE = [(0, 0), (10, 0), (10, 4), (4, 4), (4, 10), (0, 10)]      # counter-clockwise, concave


def test_to_enu_matches_the_ground_station_projection():
    sys.path.insert(0, os.path.join(HERE, "..", "aksa_ground_station"))
    from aksa_ground_station import geo
    site = geo.get_site("campus_lawn")
    lat, lon = geo.local_to_geo(site, 250.0, -100.0)        # 250 m north, 100 m west
    x, y = campus.to_enu((site.home_lat, site.home_lon), lat, lon)
    assert abs(x + 100.0) < 1e-6 and abs(y - 250.0) < 1e-6    # ENU: x east, y north


def test_ear_clipping_covers_a_concave_polygon_exactly():
    triangles = campus.triangulate(L_SHAPE)
    assert len(triangles) == len(L_SHAPE) - 2
    assert abs(sum(abs(campus.area_of(list(t))) for t in triangles) - abs(campus.area_of(L_SHAPE))) < 1e-9
    assert all(campus.area_of(list(t)) > 0 for t in triangles)       # all face up


def test_inside_and_near_polygon():
    box = campus.bounds(L_SHAPE)
    assert campus.inside(L_SHAPE, 2, 8) and not campus.inside(L_SHAPE, 6, 6)      # the notch is outside
    assert campus.near_polygon(L_SHAPE, box, 6, 6, 3.0)                           # but within 3 m of the wall
    assert not campus.near_polygon(L_SHAPE, box, 30, 30, 3.0)
    assert campus.ccw(L_SHAPE[::-1]) == L_SHAPE or campus.area_of(campus.ccw(L_SHAPE[::-1])) > 0


def test_building_height_rules():
    import random
    rng = random.Random(1)
    assert campus.building_height(rng, {"height": "12 m"}) == 12.0
    assert abs(campus.building_height(rng, {"building:levels": "4"}) - (4 * 3.3 + 1.0)) < 1e-9
    assert campus.building_height(rng, {"height": "500"}) == campus.MAX_HEIGHT
    assert 2.5 <= campus.building_height(rng, {"building": "garage"}) <= 3.6      # 3 m, varied


def test_the_real_data_makes_a_sane_world():
    from aksa_ground_station import geo
    site = geo.get_site("campus_lawn")
    osm = campus.load_osm(os.path.join(HERE, "data", "campus_full.osm.json"), (site.home_lat, site.home_lon))
    buildings = campus.make_buildings(__import__("random").Random(1), osm)
    assert len(buildings) > 100 and len(osm["roads"]) > 100
    # every footprint is near the search area (inside the fetched box) and has positive area (a few are tiny sheds)
    for b in buildings:
        assert campus.area_of(b["poly"]) > 0.0
        assert -1000 < b["box"][0] < 900 and -400 < b["box"][2] < 1600
    assert all(math.isfinite(v) for b in buildings for p in b["poly"] for v in p)
