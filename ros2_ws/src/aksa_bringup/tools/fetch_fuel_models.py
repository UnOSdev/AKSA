#!/usr/bin/env python3
"""Download the human/animal models used by the AKSA forest world from Gazebo Fuel.

Writes aksa_bringup/models/<local>/{meshes,materials,model.config,metadata.pbtxt} and
models/ATTRIBUTION.md. Needs internet and Pillow (python3-pil). Textures are shrunk to at
most --max-texture pixels: a person is only ~10 px wide in the drone camera, and full-size
textures would cost hundreds of MB of RAM/VRAM on the target machine.

The downloaded archives are untrusted: they are extracted into a temporary directory, entries
with absolute or '..' paths are rejected, and only meshes, textures and model metadata are
copied (no SDF, no scripts). The world generator (generate_forest_world.py) defines how each
mesh is oriented, scaled and heated.

Usage: python3 tools/fetch_fuel_models.py [--out models] [--max-texture 512]
"""
import argparse
import io
import json
import os
import shutil
import tempfile
import urllib.parse
import urllib.request
import zipfile

from PIL import Image

# local name -> (Fuel owner, Fuel model name, version)
MODELS = {
    "person_standing": ("OpenRobotics", "Standing person", 3),
    "person_casual_female": ("OpenRobotics", "Casual female", 4),
    "person_walking": ("OpenRobotics", "Walking person", 3),
    "person_rescue_randy": ("OpenRobotics", "Rescue Randy", 3),
    "person_rescue_randy_sitting": ("OpenRobotics", "Rescue Randy Sitting", 8),
    "person_female_visitor": ("OpenRobotics", "FemaleVisitor", 2),
    "person_phone_visitor": ("OpenRobotics", "MaleVisitorOnPhone", 2),
    "person_nurse": ("OpenRobotics", "Nurse", 2),
    "person_scrubs": ("OpenRobotics", "Scrubs", 2),
    "person_kid_sitting": ("OpenRobotics", "VisitorKidSit", 2),
    "person_survivor_prone": ("OpenRobotics", "Survivor Male", 2),
    "animal_bull": ("GoogleResearch", "Schleich_Hereford_Bull", 1),
    "animal_horse": ("GoogleResearch", "Breyer_Horse_Of_The_Year_2015", 1),
    "animal_lion": ("GoogleResearch", "Schleich_Lion_Action_Figure", 1),
    "animal_rhino": ("GoogleResearch", "Schleich_African_Black_Rhino", 1),
}
KEEP_TOP = ("meshes", "materials", "model.config", "metadata.pbtxt")
IMAGE_EXT = (".png", ".jpg", ".jpeg")
API = "https://fuel.gazebosim.org/1.0"


def fetch(url):
    with urllib.request.urlopen(url, timeout=120) as r:
        return r.read()


def safe_extract(data, dest):
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        for n in z.namelist():
            if n.startswith("/") or ".." in n.split("/"):
                raise RuntimeError(f"unsafe path in archive: {n}")
        z.extractall(dest)


def shrink(path, max_px):
    with Image.open(path) as im:
        if max(im.size) <= max_px:
            return
        fmt = im.format
        im = im.copy()
    im.thumbnail((max_px, max_px), Image.LANCZOS)
    if fmt == "JPEG" and im.mode not in ("RGB", "L"):
        im = im.convert("RGB")
    im.save(path, format=fmt)


def fix_mtl_paths(model_dir):
    """OBJ materials from Google Scanned Objects say `map_Kd texture.png`, but the file lives in
    materials/textures/. Point them there so Gazebo resolves them at the first try (otherwise it
    logs 'Could not resolve file [texture.png]' for every mesh)."""
    tex_dir = os.path.join(model_dir, "materials", "textures")
    mesh_dir = os.path.join(model_dir, "meshes")
    for f in os.listdir(mesh_dir) if os.path.isdir(mesh_dir) else []:
        if not f.endswith(".mtl"):
            continue
        path = os.path.join(mesh_dir, f)
        lines = open(path).read().split("\n")
        for i, line in enumerate(lines):
            parts = line.split()
            if len(parts) == 2 and parts[0].startswith("map_") and "/" not in parts[1]:
                if os.path.isfile(os.path.join(tex_dir, parts[1])):
                    lines[i] = f"{parts[0]} ../materials/textures/{parts[1]}"
        open(path, "w").write("\n".join(lines))


def fix_dae_paths(model_dir):
    """A COLLADA file may name its texture without a folder, while the file lives in
    materials/textures/. Point it there (and take spaces out of the file name)."""
    tex_dir = os.path.join(model_dir, "materials", "textures")
    mesh_dir = os.path.join(model_dir, "meshes")
    for f in os.listdir(mesh_dir) if os.path.isdir(mesh_dir) else []:
        if not f.endswith(".dae"):
            continue
        path = os.path.join(mesh_dir, f)
        with open(path, "rb") as dae:
            data = dae.read()
        for name in os.listdir(tex_dir) if os.path.isdir(tex_dir) else []:
            tag = f"<init_from>{name}</init_from>".encode()
            if tag not in data:
                continue
            new = name.replace(" ", "_")
            os.rename(os.path.join(tex_dir, name), os.path.join(tex_dir, new))
            data = data.replace(tag, f"<init_from>../materials/textures/{new}</init_from>".encode())
            with open(path, "wb") as dae:
                dae.write(data)


def name_texture_after_model(model_dir):
    """Every Google Scanned Object calls its texture `texture.png`. Gazebo drew all four animals
    with the same picture while the names were equal, so rename it after the model's folder."""
    tex_dir = os.path.join(model_dir, "materials", "textures")
    old = os.path.join(tex_dir, "texture.png")
    if not os.path.isfile(old):
        return
    name = os.path.basename(model_dir) + ".png"
    os.rename(old, os.path.join(tex_dir, name))
    mesh_dir = os.path.join(model_dir, "meshes")
    for f in os.listdir(mesh_dir):
        if f.endswith(".mtl"):
            path = os.path.join(mesh_dir, f)
            text = open(path).read().replace("textures/texture.png", f"textures/{name}")
            open(path, "w").write(text)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument("--out", default=os.path.join(here, "..", "models"))
    ap.add_argument("--max-texture", type=int, default=512)
    a = ap.parse_args()
    out = os.path.abspath(a.out)
    os.makedirs(out, exist_ok=True)

    credits = []
    for local, (owner, name, version) in MODELS.items():
        enc = urllib.parse.quote(name)
        info = json.loads(fetch(f"{API}/{owner}/models/{enc}"))
        data = fetch(f"{API}/{owner}/models/{enc}/{version}/{enc}.zip")
        dest = os.path.join(out, local)
        if os.path.isdir(dest):
            shutil.rmtree(dest)
        with tempfile.TemporaryDirectory() as tmp:
            safe_extract(data, tmp)
            os.makedirs(dest)
            for top in KEEP_TOP:
                src = os.path.join(tmp, top)
                if os.path.isdir(src):
                    shutil.copytree(src, os.path.join(dest, top))
                elif os.path.isfile(src):
                    shutil.copy2(src, dest)
        fix_mtl_paths(dest)
        fix_dae_paths(dest)
        name_texture_after_model(dest)
        n_img = 0
        for root, _, files in os.walk(dest):
            for f in files:
                if f.lower().endswith(IMAGE_EXT):
                    shrink(os.path.join(root, f), a.max_texture)
                    n_img += 1
        size = sum(os.path.getsize(os.path.join(r, f)) for r, _, fs in os.walk(dest) for f in fs)
        lic = info.get("license_name", "unknown")
        credits.append((local, owner, name, version, lic))
        print(f"{local:30s} {size / 1024:8.0f} KiB  {n_img:2d} textures  {lic}")

    with open(os.path.join(out, "ATTRIBUTION.md"), "w") as f:
        f.write("# Model attribution\n\nDownloaded from Gazebo Fuel (https://app.gazebosim.org) by "
                "tools/fetch_fuel_models.py. Textures were downscaled; geometry is unchanged.\n\n"
                "| Local name | Fuel model | Owner | Version | License |\n|---|---|---|---|---|\n")
        for local, owner, name, version, lic in credits:
            f.write(f"| {local} | {name} | {owner} | {version} | {lic} |\n")


if __name__ == "__main__":
    main()
