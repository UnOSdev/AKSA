"""
The annotated camera pictures that RViz shows.

The panels there are only about 340 pixels wide, so lines and text are drawn large.
"""
import dataclasses

import cv2
import numpy as np

# RGB
LABEL_COLORS = {'human': (255, 40, 40), 'animal': (255, 220, 0), 'other': (180, 180, 180)}
HOTSPOT_COLOR = (0, 255, 255)
UNCONFIRMED_COLOR = (150, 150, 150)


@dataclasses.dataclass
class Mark:
    """A candidate of the current frame and what its track says it is."""

    box: tuple          # (left, top, width, height) in the thermal image
    id: int
    label: str
    confidence: float
    confirmed: bool


def _text(view, text, corner, color, size, thickness):
    """Text with a dark outline, kept inside the picture."""
    (width, height), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, size, thickness)
    x = int(min(max(corner[0], 2), view.shape[1] - width - 2))
    y = int(min(max(corner[1], height + 2), view.shape[0] - 4))
    for paint, weight in (((0, 0, 0), thickness + 3), (color, thickness)):
        cv2.putText(view, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, paint, weight,
                    cv2.LINE_AA)


def rgb_view(rgb, marks, thermal_width):
    """Copy of the RGB frame with a labelled box round each detected person and animal."""
    view = rgb.copy()
    scale = rgb.shape[1] / thermal_width
    for mark in marks:
        if not mark.confirmed or mark.label == 'other':
            continue
        left, top, width, height = (scale * v for v in mark.box)
        # a target is only a few pixels: keep the box big enough to be seen in a small panel
        half_width, half_height = max(width / 2 + 12, 44), max(height / 2 + 12, 44)
        u, v = left + width / 2, top + height / 2
        color = LABEL_COLORS[mark.label]
        corner = (int(u - half_width), int(v - half_height))
        cv2.rectangle(view, corner, (int(u + half_width), int(v + half_height)), color, 6)
        _text(view, f'{mark.label} {mark.confidence:.2f} #{mark.id}',
              (corner[0], corner[1] - 14), color, 1.8, 4)
    return view


def thermal_view(thermal, threshold_k, marks, low_k=283.0, high_k=318.0):
    """
    False-colour thermal frame with the hot spots outlined.

    The cyan outline surrounds every pixel above the detection threshold. A box is drawn round
    each candidate; confirmed tracks also get their number and label.
    """
    grey = np.clip((thermal / 100.0 - low_k) / (high_k - low_k) * 255.0, 0, 255)
    view = cv2.applyColorMap(grey.astype(np.uint8), cv2.COLORMAP_INFERNO)[..., ::-1].copy()
    hot = (thermal > threshold_k * 100).astype(np.uint8)
    # two pixels wider than the hot region, so that the outline does not cover it
    contours, _ = cv2.findContours(cv2.dilate(hot, np.ones((5, 5), np.uint8)),
                                   cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(view, contours, -1, HOTSPOT_COLOR, 2)
    for mark in marks:
        left, top, width, height = mark.box
        color = LABEL_COLORS[mark.label] if mark.confirmed else UNCONFIRMED_COLOR
        cv2.rectangle(view, (left - 9, top - 9), (left + width + 8, top + height + 8), color, 2)
        if mark.confirmed:
            _text(view, f'{mark.label} #{mark.id}', (left - 9, top - 16), color, 0.8, 2)
    return view
