"""Real-world position of the simulation: sites near Yildiz Technical University, and map tile maths.

The simulation runs in metres (NED from the spawn point). `Site.home_*` is where the spawn point lies on
the real Earth; the map background is only a georeferenced picture behind our own world, the Gazebo forest
is NOT the real terrain under it.
"""
import json
import math
import os
from dataclasses import dataclass
from pathlib import Path

EARTH_RADIUS = 6371008.8          # m, mean radius: plenty for an area under 2 km
TILE_SIZE = 256
MAX_TILE_ZOOM = 17                # OpenTopoMap's last level
TILE_URL = "https://a.tile.opentopomap.org/{z}/{x}/{y}.png"
ATTRIBUTION = "(c) OpenStreetMap contributors, SRTM | style (c) OpenTopoMap (CC-BY-SA)"


def tile_dir():
    """Folder of the map tiles: $AKSA_TILE_DIR, else the tiles shipped in the package (share/.../map_tiles)."""
    if os.environ.get("AKSA_TILE_DIR"):
        return Path(os.environ["AKSA_TILE_DIR"])
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("aksa_ground_station")) / "map_tiles"


@dataclass(frozen=True)
class Site:
    name: str
    label: str
    home_lat: float
    home_lon: float
    home_alt_m: float


def load_sites(path=None):
    """(default site name, {name: Site}) from sites.json (next to this file unless a path is given)."""
    data = json.loads(Path(path or Path(__file__).with_name("sites.json")).read_text())
    return data["default"], {k: Site(k, v["label"], v["home_lat"], v["home_lon"], v["home_alt_m"])
                             for k, v in data["sites"].items()}


def get_site(name=None):
    default, sites = load_sites()
    name = name or default
    if name not in sites:
        raise KeyError(f"unknown site {name!r}; known: {', '.join(sites)}")
    return sites[name]


def local_to_geo(site_or_anchor, north, east):
    """(lat, lon) in degrees of a point north/east metres from the anchor (equirectangular)."""
    lat0, lon0 = anchor_of(site_or_anchor)
    lat = lat0 + math.degrees(north / EARTH_RADIUS)
    lon = lon0 + math.degrees(east / (EARTH_RADIUS * math.cos(math.radians(lat0))))
    return lat, lon


def geo_to_local(site_or_anchor, lat, lon):
    """(north, east) metres of a latitude/longitude from the anchor."""
    lat0, lon0 = anchor_of(site_or_anchor)
    return (math.radians(lat - lat0) * EARTH_RADIUS,
            math.radians(lon - lon0) * EARTH_RADIUS * math.cos(math.radians(lat0)))


def anchor_of(x):
    return (x.home_lat, x.home_lon) if isinstance(x, Site) else x


def tile_of(lat, lon, zoom):
    """Fractional Web Mercator tile coordinates (x east, y south) of a latitude/longitude."""
    n = 2 ** zoom
    return ((lon + 180.0) / 360.0 * n,
            (1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0 * n)


def tile_corner(x, y, zoom):
    """(lat, lon) of the north-west corner of tile (x, y)."""
    n = 2 ** zoom
    return (math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y / n)))), x / n * 360.0 - 180.0)


def metres_per_tile_pixel(lat, zoom):
    return 2 * math.pi * EARTH_RADIUS * math.cos(math.radians(lat)) / (TILE_SIZE * 2 ** zoom)


def zoom_for(metres_per_pixel, lat, lowest=13):
    """The tile level whose pixels are about as big as the screen's (never coarser than half a pixel step)."""
    best = lowest
    for zoom in range(lowest, MAX_TILE_ZOOM + 1):
        best = zoom
        if metres_per_tile_pixel(lat, zoom) <= metres_per_pixel * 1.2:
            break
    return best


def tiles_in(lat_range, lon_range, zoom):
    """All (x, y) tiles covering a latitude/longitude box."""
    x0, y1 = tile_of(min(lat_range), min(lon_range), zoom)
    x1, y0 = tile_of(max(lat_range), max(lon_range), zoom)
    return [(x, y) for x in range(int(x0), int(x1) + 1) for y in range(int(y0), int(y1) + 1)]


def home_value(name, field):
    """Launch helper: one number of a site as text ('lat', 'lon' or 'alt'); '' for the name 'none', which
    leaves PX4's own home and the map background off."""
    if name in ("", "none"):
        return ""
    site = get_site(name)
    return repr({"lat": site.home_lat, "lon": site.home_lon, "alt": site.home_alt_m}[field])
