#!/usr/bin/env python3
"""Generate the AKSA campus world: the area around a real site, built from OpenStreetMap data.

A bonus world next to the forest worlds (the forest stays the main one). Same coordinates, spawn point,
search area, cameras, thermal rules, entity models and scenario format as generate_forest_world.py, which
this script imports for everything that is not specific to OpenStreetMap:
  - ground texture: land use (grass, park, wood, ...) and the roads and paths painted from the OSM outlines
  - buildings: every footprint extruded to a flat-roofed block (height from the tags, else a default)
  - trees: inside OSM wood / forest / scrub areas, sparsely in parks and on grass, along tree rows;
    never on buildings or roads
  - people and animals: walk between random points of the search area, outside buildings
Like the trees, buildings have no collision (visual only); the ground is flat (the real terrain under the
map is not modelled), roads are paint at ambient temperature.

The data comes from one Overpass request (datasets/osm, copy in data/), (c) OpenStreetMap contributors,
ODbL. Home (the spawn point, world origin) = the site's home position in aksa_ground_station/sites.json.

usage: python3 tools/generate_campus_world.py --out worlds/aksa_campus.sdf [--site campus_lawn] [--seed 1]
       python3 tools/generate_campus_world.py --assets-for worlds/aksa_campus.scenario.json   (used by colcon)
"""
import argparse
import hashlib
import json
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
import generate_forest_world as fw  # noqa: E402

fw.sys.dont_write_bytecode = True
EARTH_RADIUS = 6371008.8     # same as aksa_ground_station.geo
DEFAULT_EXTENT = (-860.0, 710.0, -330.0, 1470.0)   # east min/max, north min/max from home: the whole campus + margin
GROUND_MPP = 0.55            # metres per ground texture pixel
MAX_TREES = 4000
ROAD_WIDTH = {   # metres, painted
    "motorway": 12.0, "trunk": 10.0, "primary": 9.0, "primary_link": 6.0, "secondary": 8.0,
    "secondary_link": 6.0, "tertiary": 7.0, "residential": 6.0, "unclassified": 5.5, "living_street": 5.0,
    "service": 4.0, "pedestrian": 4.0, "cycleway": 2.5, "footway": 1.8, "path": 1.5, "steps": 1.8,
    "track": 3.0,
}
GRASS, LUSH, WOOD_FLOOR, EARTH = (78, 98, 44), (50, 84, 36), (44, 62, 30), (112, 94, 62)
LAND_COLOUR = {
    ("landuse", "grass"): LUSH, ("leisure", "park"): LUSH, ("leisure", "garden"): LUSH,
    ("leisure", "pitch"): (60, 112, 52), ("landuse", "forest"): WOOD_FLOOR, ("natural", "wood"): WOOD_FLOOR,
    ("natural", "scrub"): (58, 78, 36), ("natural", "grassland"): GRASS,
    ("landuse", "industrial"): (118, 112, 100), ("landuse", "construction"): EARTH,
    ("landuse", "residential"): (98, 98, 70), ("natural", "water"): (70, 100, 120),
}
ROAD_COLOUR, PATH_COLOUR, BUILDING_GROUND = (60, 60, 64), (150, 140, 120), (92, 90, 86)
WALLS = ((0.80, 0.76, 0.68), (0.72, 0.72, 0.70), (0.84, 0.80, 0.72), (0.66, 0.62, 0.58))
ROOFS = ((0.34, 0.34, 0.36), (0.45, 0.20, 0.15), (0.50, 0.50, 0.50), (0.28, 0.30, 0.32))
DENSITY_PER_HA = {("natural", "wood"): 150.0, ("landuse", "forest"): 150.0, ("natural", "scrub"): 40.0,
                  ("leisure", "park"): 12.0, ("landuse", "grass"): 5.0, ("leisure", "garden"): 12.0}
HEIGHT_BY_TYPE = {"house": 7.0, "residential": 9.0, "apartments": 15.0, "garage": 3.0, "garages": 3.0,
                  "roof": 3.5, "shed": 3.0, "construction": 6.0, "kiosk": 3.0, "service": 4.0}
DEFAULT_HEIGHT, MAX_HEIGHT, LEVEL_HEIGHT = 10.0, 30.0, 3.3


# --- OpenStreetMap -> world metres -----------------------------------------------------------------
def to_enu(home, lat, lon):
    """(x east, y north) metres from the home position."""
    return (math.radians(lon - home[1]) * EARTH_RADIUS * math.cos(math.radians(home[0])),
            math.radians(lat - home[0]) * EARTH_RADIUS)


def load_osm(path, home):
    """Buildings, roads and land areas as lists of dicts with ENU points."""
    with open(path) as f:
        elements = json.load(f)["elements"]
    out = {"buildings": [], "roads": [], "areas": [], "tree_rows": [], "tree_nodes": []}
    for e in elements:
        tags, geometry = e.get("tags", {}), e.get("geometry")
        if e["type"] == "node" and tags.get("natural") == "tree":
            out["tree_nodes"].append(to_enu(home, e["lat"], e["lon"]))
            continue
        if e["type"] != "way" or not geometry:
            continue    # the two building relations (courtyards) are skipped
        pts = [to_enu(home, g["lat"], g["lon"]) for g in geometry]
        if "building" in tags:
            if len(pts) >= 4 and pts[0] == pts[-1]:
                out["buildings"].append({"pts": pts[:-1], "tags": tags, "id": e["id"]})
        elif "highway" in tags:
            if tags["highway"] in ROAD_WIDTH:
                out["roads"].append({"pts": pts, "kind": tags["highway"], "id": e["id"]})
        elif tags.get("natural") == "tree_row":
            out["tree_rows"].append({"pts": pts})
        elif len(pts) >= 4 and pts[0] == pts[-1]:
            for key in ("landuse", "natural", "leisure"):
                if (key, tags.get(key)) in LAND_COLOUR:
                    out["areas"].append({"pts": pts[:-1], "key": (key, tags[key]), "id": e["id"]})
                    break
    return out


def area_of(pts):
    return 0.5 * sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1]
                     for i in range(len(pts)))


def ccw(pts):
    return pts if area_of(pts) > 0 else pts[::-1]


def inside(pts, x, y):
    c = False
    for i in range(len(pts)):
        (ax, ay), (bx, by) = pts[i], pts[(i + 1) % len(pts)]
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            c = not c
    return c


def bounds(pts):
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return min(xs), max(xs), min(ys), max(ys)


def near_polygon(poly, box, x, y, margin):
    """Inside the polygon or within `margin` metres of its outline."""
    if not (box[0] - margin <= x <= box[1] + margin and box[2] - margin <= y <= box[3] + margin):
        return False
    if inside(poly, x, y):
        return True
    return any(fw.segment_distance(x, y, *poly[i], *poly[(i + 1) % len(poly)]) < margin for i in range(len(poly)))


def triangulate(poly):
    """Ear clipping of a simple counter-clockwise polygon; returns triangles of points."""
    pts = list(poly)
    tris = []
    guard = 0
    while len(pts) > 3 and guard < 10 * len(poly) ** 2:
        guard += 1
        for i in range(len(pts)):
            a, b, c = pts[i - 1], pts[i], pts[(i + 1) % len(pts)]
            if (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) <= 1e-9:
                continue    # reflex or flat corner
            if any(p not in (a, b, c) and inside([a, b, c], *p) for p in pts):
                continue
            tris.append((a, b, c))
            del pts[i]
            break
        else:
            break    # not a simple polygon: leave the rest open
    if len(pts) == 3:
        tris.append(tuple(pts))
    return tris


# --- the world -------------------------------------------------------------------------------------
def building_height(rng, tags):
    try:
        h = float(str(tags["height"]).split()[0])
    except (KeyError, ValueError):
        try:
            h = float(tags["building:levels"]) * LEVEL_HEIGHT + 1.0
        except (KeyError, ValueError):
            h = HEIGHT_BY_TYPE.get(tags.get("building"), DEFAULT_HEIGHT) * rng.uniform(0.9, 1.15)
    return min(max(h, 2.5), MAX_HEIGHT)


def make_buildings(rng, osm):
    out = []
    for b in osm["buildings"]:
        poly = ccw(b["pts"])
        out.append({"poly": poly, "box": bounds(poly), "h": building_height(rng, b["tags"]),
                    "wall": rng.randrange(len(WALLS)), "roof": rng.randrange(len(ROOFS))})
    return out


def write_building_mesh(folder, buildings):
    fw.write_mtl(os.path.join(folder, "buildings.mtl"),
                 [(f"wall{i}", c) for i, c in enumerate(WALLS)] + [(f"roof{i}", c) for i, c in enumerate(ROOFS)])
    mesh = fw.MeshBuilder()
    for b in buildings:
        poly, h = b["poly"], b["h"]
        for i in range(len(poly)):
            (ax, ay), (bx, by) = poly[i], poly[(i + 1) % len(poly)]
            if math.hypot(bx - ax, by - ay) > 0.05:
                mesh.add(f"wall{b['wall']}", [(ax, ay, 0.0), (bx, by, 0.0), (bx, by, h), (ax, ay, h)])
        for tri in triangulate(poly):
            mesh.add(f"roof{b['roof']}", [(x, y, h) for x, y in tri])
    mesh.write(os.path.join(folder, "buildings.obj"), "buildings.mtl")


def noise_image(rng, cell, width, height):
    """Smooth value noise in 0..1 over the ground rectangle (cell = metres between random values)."""
    nx, ny = int(width * GROUND_MPP / cell) + 3, int(height * GROUND_MPP / cell) + 3
    grid = np.array([[rng.random() for _ in range(nx)] for _ in range(ny)], dtype=np.float32)
    return cv2.resize(grid, (width, height), interpolation=cv2.INTER_CUBIC)


def ground_size(extent):
    """Pixels (width, height) of the ground texture for an extent (east min/max, north min/max)."""
    return (int(round((extent[1] - extent[0]) / GROUND_MPP)), int(round((extent[3] - extent[2]) / GROUND_MPP)))


def write_ground_mesh(folder, extent):
    """One flat rectangle over the extent with the ground texture (the world is flat; no Ks: sun glare)."""
    x0, x1, y0, y1 = extent
    with open(os.path.join(folder, "terrain.mtl"), "w") as f:
        f.write("newmtl ground\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nmap_Kd ground.png\n")
    with open(os.path.join(folder, "terrain.obj"), "w") as f:
        f.write("mtllib terrain.mtl\n")
        for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            f.write(f"v {x:g} {y:g} 0\n")
        f.write("vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nvn 0 0 1\nusemtl ground\n")
        f.write("f 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n")


def write_ground_texture(path, rng, osm, buildings, extent):
    w, h = ground_size(extent)
    px, py = (extent[1] - extent[0]) / w, (extent[3] - extent[2]) / h

    def pix(points):
        return np.array([[(x - extent[0]) / px, (extent[3] - y) / py] for x, y in points], np.float32)

    img = np.zeros((h, w, 3), np.uint8)
    img[:] = GRASS[::-1]    # BGR
    # bigger areas first, so smaller ones stay visible on top
    for area in sorted(osm["areas"], key=lambda a: -abs(area_of(a["pts"]))):
        cv2.fillPoly(img, [np.round(pix(area["pts"])).astype(np.int32)], LAND_COLOUR[area["key"]][::-1])
    for b in buildings:
        cv2.fillPoly(img, [np.round(pix(b["poly"])).astype(np.int32)], BUILDING_GROUND[::-1])
    for road in sorted(osm["roads"], key=lambda r: -ROAD_WIDTH[r["kind"]]):
        width = ROAD_WIDTH[road["kind"]]
        colour = PATH_COLOUR if width < 3.0 else ROAD_COLOUR
        cv2.polylines(img, [np.round(pix(road["pts"])).astype(np.int32)], False, colour[::-1],
                      thickness=max(1, int(round(width / GROUND_MPP))), lineType=cv2.LINE_AA)
    shade = 0.88 + 0.12 * noise_image(rng, 30.0, w, h) + 0.14 * (noise_image(rng, 3.0, w, h) - 0.5)
    for r0 in range(0, h, 512):    # in strips: a whole-image float copy would take about 400 MB
        strip = img[r0:r0 + 512].astype(np.float32) * shade[r0:r0 + 512, :, None]
        img[r0:r0 + 512] = np.clip(strip, 0, 255).astype(np.uint8)
    cv2.imwrite(path, img)


def make_trees(rng, osm, buildings, crown_scale, extent, max_trees):
    """Tree positions: dense in woods, sparse in parks and on grass, mapped single trees and tree rows; never on
    buildings or roads. At most max_trees (a random subset, so the cap thins every area alike)."""
    spots = [tuple(p) for p in osm["tree_nodes"]]
    for area in osm["areas"]:
        density = DENSITY_PER_HA.get(area["key"])
        if not density:
            continue
        bx0, bx1, by0, by1 = bounds(area["pts"])
        for _ in range(int(abs(area_of(area["pts"])) / 10000.0 * density)):
            x, y = rng.uniform(bx0, bx1), rng.uniform(by0, by1)
            if inside(area["pts"], x, y):
                spots.append((x, y))
    for row in osm["tree_rows"]:
        for (ax, ay), (bx, by) in zip(row["pts"], row["pts"][1:]):
            steps = max(1, int(math.hypot(bx - ax, by - ay) / 8.0))
            for k in range(steps):
                spots.append((ax + (bx - ax) * k / steps + rng.uniform(-0.7, 0.7),
                              ay + (by - ay) * k / steps + rng.uniform(-0.7, 0.7)))
    spots = [(x, y) for x, y in spots if extent[0] <= x <= extent[1] and extent[2] <= y <= extent[3]]
    roads = [(r["pts"], ROAD_WIDTH[r["kind"]] / 2 + 1.5, bounds(r["pts"])) for r in osm["roads"]]
    clear = []
    for x, y in spots:
        if any(near_polygon(b["poly"], b["box"], x, y, 2.5) for b in buildings):
            continue
        if any(bx[0] - m <= x <= bx[1] + m and bx[2] - m <= y <= bx[3] + m
               and any(fw.segment_distance(x, y, *p[i], *p[i + 1]) < m for i in range(len(p) - 1))
               for p, m, bx in roads):
            continue
        clear.append((x, y))
    if len(clear) > max_trees:
        clear = sorted(rng.sample(clear, max_trees))
    trees = []
    for x, y in clear:
        tree = fw.tree_params(rng, 1, crown_scale)[0]
        tree["x"], tree["y"] = x, y
        trees.append(tree)
    return trees


def flat_terrain():
    n = int(round(2 * fw.TERRAIN_HALF / fw.TERRAIN_STEP)) + 1
    return fw.Terrain(fw.TERRAIN_HALF, fw.TERRAIN_STEP, [[0.0] * n for _ in range(n)])


def digest(settings):
    h = hashlib.sha256(json.dumps(settings, sort_keys=True).encode())
    for path in (os.path.realpath(__file__), fw.__file__, os.path.join(HERE, "..", "aksa_bringup", "terrain.py"),
                 os.path.join(HERE, "..", "data", settings["osm"])):
        with open(path, "rb") as f:
            h.update(f.read())
    return h.hexdigest()


def build(settings):
    """Everything derived from the settings: (terrain, buildings, trees, osm)."""
    home = (settings["home_lat"], settings["home_lon"])
    osm = load_osm(os.path.join(HERE, "..", "data", settings["osm"]), home)
    buildings = make_buildings(fw.stream(settings["seed"], "buildings"), osm)
    trees = make_trees(fw.stream(settings["seed"], "trees"), osm, buildings, settings["crown_scale"],
                       settings["extent"], settings["max_trees"])
    return flat_terrain(), buildings, trees, osm


def build_assets(folder, settings, terrain, buildings, trees, osm):
    stamp = os.path.join(folder, "stamp.txt")
    wanted = digest(settings)
    if os.path.isfile(stamp) and open(stamp).read().strip() == wanted:
        return False
    os.makedirs(folder, exist_ok=True)
    for old in os.listdir(folder):
        os.remove(os.path.join(folder, old))
    seed = settings["seed"]
    write_ground_texture(os.path.join(folder, "ground.png"), fw.stream(seed, "texture"), osm, buildings,
                         settings["extent"])
    write_ground_mesh(folder, settings["extent"])
    fw.write_forest_meshes(folder, fw.stream(seed, "leaves"), trees, terrain, settings["leaves"], settings["leaf_size"])
    write_building_mesh(folder, buildings)
    with open(stamp, "w") as f:
        f.write(wanted + "\n")
    return True


def building_model(assets):
    return "\n".join([
        '    <model name="buildings">', "      <static>true</static>", '      <link name="link">',
        f'        <visual name="campus_buildings"><geometry><mesh><uri>model://{assets}/buildings.obj</uri>'
        "</mesh></geometry></visual>", "      </link>", "    </model>"])


def route_sampler(buildings):
    """Replacement for generate_forest_world.walkable_loop: stops and legs stay clear of buildings."""
    pad = 20.0    # only buildings near the search area can matter: checking thousands is slow
    buildings = [b for b in buildings if b["box"][1] > fw.AREA_X[0] - pad and b["box"][0] < fw.AREA_X[1] + pad
                 and b["box"][3] > fw.AREA_Y[0] - pad and b["box"][2] < fw.AREA_Y[1] + pad]

    def blocked(x, y):
        return any(near_polygon(b["poly"], b["box"], x, y, 3.0) for b in buildings)

    def free(a, c):
        length = math.dist(a, c)
        steps = max(2, int(length / 1.5))
        return not any(blocked(a[0] + (c[0] - a[0]) * k / steps, a[1] + (c[1] - a[1]) * k / steps)
                       for k in range(steps + 1))

    def walkable_loop(rng, n_stops, _obstacles):
        for _ in range(2000):
            pts = []
            for _ in range(300):
                p = (rng.uniform(*fw.AREA_X), rng.uniform(*fw.AREA_Y))
                if not blocked(*p) and (not pts or free(pts[-1], p)):
                    pts.append(p)
                    if len(pts) == n_stops:
                        break
            if len(pts) == n_stops and free(pts[-1], pts[0]):
                return pts
        raise RuntimeError("no building-free route found")

    return walkable_loop


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--site", default="campus_lawn", help="a site of aksa_ground_station/sites.json")
    ap.add_argument("--osm", default="campus_full.osm.json", help="file in data/ (Overpass 'out geom' JSON)")
    ap.add_argument("--extent", type=float, nargs=4, default=DEFAULT_EXTENT, metavar=("E_MIN", "E_MAX", "N_MIN", "N_MAX"),
                    help="ground, trees and buildings are made for this box (metres east/north of home)")
    ap.add_argument("--max-trees", type=int, default=MAX_TREES)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--crown-scale", type=float, default=1.4)
    ap.add_argument("--leaves", type=int, default=100)
    ap.add_argument("--leaf-size", type=float, default=0.12)
    ap.add_argument("--humans", type=int, default=5)
    ap.add_argument("--animals", type=int, default=8)
    ap.add_argument("--human-models", nargs="+", metavar="MODEL", choices=[h["model"] for h in fw.HUMANS])
    ap.add_argument("--out", default="aksa_campus.sdf")
    ap.add_argument("--models-dir", default=os.path.join(HERE, "..", "models"))
    ap.add_argument("--assets-for", metavar="SCENARIO", help="only recreate missing or outdated meshes (colcon build)")
    a = ap.parse_args()

    if a.assets_for:
        with open(a.assets_for) as f:
            settings = json.load(f)["generator"]
        stem = os.path.basename(a.assets_for).split(".")[0]
    else:
        sys.path.insert(0, os.path.join(HERE, "..", "..", "aksa_ground_station"))
        from aksa_ground_station.geo import get_site
        site = get_site(a.site)
        settings = dict(kind="campus", seed=a.seed, site=site.name, home_lat=site.home_lat, home_lon=site.home_lon,
                        osm=a.osm, extent=list(a.extent), max_trees=a.max_trees, crown_scale=a.crown_scale, leaves=a.leaves, leaf_size=a.leaf_size)
        stem = os.path.basename(a.out)
        stem = stem[:-4] if stem.endswith(".sdf") else stem
    terrain, buildings, trees, osm = build(settings)
    assets = f"{stem}_scenery"
    built = build_assets(os.path.join(a.models_dir, assets), settings, terrain, buildings, trees, osm)
    if a.assets_for:
        print(f"{assets}: {'meshes written' if built else 'up to date'}")
        return

    out_dir = os.path.dirname(os.path.abspath(a.out))
    terrain.save(os.path.join(out_dir, f"{stem}.terrain.json"))
    fw.walkable_loop = route_sampler(buildings)    # entity() -> trajectory() calls it by this name
    header = fw.HEADER.format(seed=settings["seed"]).replace("47.397971057728974", repr(settings["home_lat"])) \
        .replace("8.546163739800146", repr(settings["home_lon"]))
    parts = [header, fw.scenery_models(trees, assets), building_model(assets)]
    entries = []
    rng = fw.stream(settings["seed"], "entities")
    people = fw.HUMANS
    if a.human_models:
        people = [next(h for h in fw.HUMANS if h["model"] == name) for name in a.human_models]
    for kind, n, pool in (("human", a.humans, people), ("animal", a.animals, fw.ANIMALS)):
        for i in range(n):
            sdf, entry = fw.entity(rng, f"{kind}_{i}", kind, pool[i % len(pool)], terrain, [])
            parts.append(sdf)
            entries.append(entry)
    parts.append(fw.FOOTER)
    with open(a.out, "w") as f:
        f.write("\n".join(p for p in parts if p))
    scenario = os.path.join(out_dir, f"{stem}.scenario.json")
    with open(scenario, "w") as f:
        json.dump({"seed": settings["seed"], "world": "aksa_forest", "terrain": f"{stem}.terrain.json",
                   "generator": settings, "entities": entries}, f, indent=1)
        f.write("\n")
    print(f"wrote {a.out}: ground {ground_size(settings['extent'])} px, {len(buildings)} buildings, {len(trees)} trees, {a.humans} humans, {a.animals} animals "
          f"(site {settings['site']}, seed {settings['seed']}); scenario: {scenario}")


if __name__ == "__main__":
    main()
