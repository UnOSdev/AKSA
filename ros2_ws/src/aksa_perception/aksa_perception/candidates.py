"""Hot regions in a thermal image, placed on the ground."""
import dataclasses

import cv2
import numpy as np

from aksa_perception import geometry

COUNTS_PER_KELVIN = 100.0


@dataclasses.dataclass
class Candidate:
    """One hot region of one frame. Pixel values refer to the thermal image."""

    east: float
    north: float
    area_m2: float        # apparent area, seen along the viewing direction
    pixels: int
    max_k: float
    box: tuple            # (left, top, width, height)
    distance: float       # camera to ground point, m
    off_nadir: float      # angle of the viewing ray from straight down, rad


def find_candidates(thermal, position, rotation, terrain_height, threshold_k=300.0,
                    min_pixels=4, merge_radius=3, target_height=0.7):
    """
    Candidates in a raw thermal image (uint16, kelvin = value / 100).

    Hot pixels closer than about 2 * merge_radius pixels count as one region, so that a body
    split by leaves stays one candidate. Regions touching the image border are skipped: part of
    them is outside the frame, and a later frame shows them whole.
    """
    height, width = thermal.shape
    hot = thermal > threshold_k * COUNTS_PER_KELVIN
    if not hot.any():
        return []
    size = 2 * merge_radius + 1
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
    _, labels = cv2.connectedComponents(cv2.dilate(hot.astype(np.uint8), kernel))
    ys, xs = np.nonzero(hot)
    owner = labels[ys, xs]
    f = geometry.focal_length(width)
    found = []
    for label in np.unique(owner):
        mine = owner == label
        count = int(mine.sum())
        if count < min_pixels:
            continue
        x, y = xs[mine], ys[mine]
        if x.min() == 0 or y.min() == 0 or x.max() == width - 1 or y.max() == height - 1:
            continue
        ray = geometry.pixel_ray(x.mean() + 0.5, y.mean() + 0.5, width, height, rotation)
        ground = geometry.intersect_terrain(position, ray, terrain_height, above=target_height)
        if ground is None:
            continue
        point, distance = ground
        found.append(Candidate(
            east=float(point[0]), north=float(point[1]),
            area_m2=count * (distance / f) ** 2, pixels=count,
            max_k=float(thermal[y, x].max()) / COUNTS_PER_KELVIN,
            box=(int(x.min()), int(y.min()), int(np.ptp(x)) + 1, int(np.ptp(y)) + 1),
            distance=distance, off_nadir=float(np.arccos(np.clip(-ray[2], -1.0, 1.0)))))
    return found


def crop(image, center_u, center_v, size):
    """Square size x size crop around (center_u, center_v), black outside the image."""
    out = np.zeros((size, size) + image.shape[2:], image.dtype)
    left, top = int(round(center_u - size / 2)), int(round(center_v - size / 2))
    x0, y0 = max(left, 0), max(top, 0)
    x1, y1 = min(left + size, image.shape[1]), min(top + size, image.shape[0])
    if x1 > x0 and y1 > y0:
        out[y0 - top:y1 - top, x0 - left:x1 - left] = image[y0:y1, x0:x1]
    return out


def rgb_crop(rgb, thermal_width, box):
    """
    Cut the picture of a candidate out of the RGB frame; this is what the classifier sees.

    box is the candidate's box in the thermal image. Returns the square crop and its (left, top)
    corner in RGB pixels.
    """
    scale = rgb.shape[1] / thermal_width
    left, top, width, height = box
    size = int(max(64, scale * max(width, height) + 16))
    u, v = scale * (left + width / 2), scale * (top + height / 2)
    return crop(rgb, u, v, size), (int(round(u - size / 2)), int(round(v - size / 2)))
