import math

from aksa_ground_station import geo


def test_sites_load_and_are_near_the_campus():
    default, sites = geo.load_sites()
    assert default in sites and len(sites) >= 3
    for site in sites.values():
        assert 41.0 < site.home_lat < 41.04 and 28.87 < site.home_lon < 28.91   # Davutpasa, Istanbul
        assert 0 < site.home_alt_m < 150


def test_local_and_geo_round_trip_and_directions():
    site = geo.get_site()
    lat, lon = geo.local_to_geo(site, 250.0, -100.0)
    assert lat > site.home_lat and lon < site.home_lon                   # north is up in latitude, west is less
    north, east = geo.geo_to_local(site, lat, lon)
    assert abs(north - 250) < 1e-6 and abs(east + 100) < 1e-6
    # 111 km per degree of latitude, about 84 km per degree of longitude at 41 N
    assert abs(geo.geo_to_local(site, site.home_lat + 1, site.home_lon)[0] - 111195) < 100
    assert abs(geo.geo_to_local(site, site.home_lat, site.home_lon + 1)[1] - 111195 * math.cos(math.radians(41.02))) < 100


def test_tile_maths():
    # a known tile: the one holding the campus at zoom 16 (checked against the downloaded map)
    x, y = geo.tile_of(41.0246, 28.8925, 16)
    assert (int(x), int(y)) == (38027, 24565)
    lat, lon = geo.tile_corner(int(x), int(y), 16)
    assert lat > 41.0246 > geo.tile_corner(int(x), int(y) + 1, 16)[0] and lon < 28.8925
    assert abs(geo.metres_per_tile_pixel(41.02, 17) - 0.9) < 0.01
    assert geo.zoom_for(0.5, 41.02) == geo.MAX_TILE_ZOOM                  # finer than the finest: use the finest
    assert geo.zoom_for(20.0, 41.02) == 13


def test_unknown_site_is_refused():
    try:
        geo.get_site("atlantis")
    except KeyError as error:
        assert "campus_lawn" in str(error)
    else:
        raise AssertionError("expected KeyError")
