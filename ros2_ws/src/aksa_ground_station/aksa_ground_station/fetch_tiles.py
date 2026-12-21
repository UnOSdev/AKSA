"""Download OpenTopoMap tiles around the sites into the tile folder (once; the window reads only from disk).

usage: ros2 run aksa_ground_station fetch_tiles [--site NAME ...] [--radius 1200] [--zooms 13 17] [--dry-run]
Be polite to the tile server: one request per second, a plain client name, tiles already on disk are skipped.
"""
import argparse
import math
import time
import urllib.request

from aksa_ground_station.geo import (MAX_TILE_ZOOM, TILE_URL, load_sites, local_to_geo, tile_dir, tiles_in)

AREA_FAR_NORTH = 450.0     # the search area reaches 400 m north of home; add a margin


def wanted_tiles(site, radius, zooms):
    """Tiles within `radius` metres of the search area's middle, for each zoom level."""
    lat0, lon0 = local_to_geo(site, AREA_FAR_NORTH / 2, 0.0)
    dlat = math.degrees(radius / 6371008.8)
    dlon = dlat / math.cos(math.radians(lat0))
    out = []
    for zoom in range(zooms[0], zooms[1] + 1):
        # the finest levels only near the area, the coarse ones wide
        r = radius if zoom < MAX_TILE_ZOOM else min(radius, 600.0)
        f = r / radius
        out += [(zoom, x, y) for x, y in tiles_in((lat0 - dlat * f, lat0 + dlat * f),
                                                  (lon0 - dlon * f, lon0 + dlon * f), zoom)]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--site", action="append")
    ap.add_argument("--radius", type=float, default=1200.0)
    ap.add_argument("--zooms", type=int, nargs=2, default=[13, MAX_TILE_ZOOM])
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    _, sites = load_sites()
    chosen = args.site or list(sites)
    todo = sorted({t for name in chosen for t in wanted_tiles(sites[name], args.radius, args.zooms)})
    missing = [t for t in todo if not (tile_dir() / str(t[0]) / str(t[1]) / f"{t[2]}.png").is_file()]
    print(f"{len(todo)} tiles wanted, {len(missing)} missing, into {tile_dir()}")
    if args.dry_run:
        return
    for i, (z, x, y) in enumerate(missing, 1):
        path = tile_dir() / str(z) / str(x) / f"{y}.png"
        path.parent.mkdir(parents=True, exist_ok=True)
        request = urllib.request.Request(TILE_URL.format(z=z, x=x, y=y),
                                         headers={"User-Agent": "aksa-student-project/1.0"})
        path.write_bytes(urllib.request.urlopen(request, timeout=30).read())
        if i % 25 == 0:
            print(f"  {i}/{len(missing)}", flush=True)
        time.sleep(1.0)
    print("done")


if __name__ == "__main__":
    main()
