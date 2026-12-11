"""Depth-image safety calculations independent of ROS."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class DepthResult:
    distance_m: float
    detected: bool


def minimum_depth(
    image: np.ndarray,
    threshold_m: float,
    roi_ratio: float = 0.4,
    scale: float = 1.0,
) -> DepthResult:
    """Return the nearest 1% of valid depth in the image's central region, in metres after multiplying by scale."""
    if image.ndim != 2 or image.size == 0:
        return DepthResult(float("inf"), False)
    ratio = min(1.0, max(0.05, roi_ratio))
    height, width = image.shape
    roi_h, roi_w = max(1, int(height * ratio)), max(1, int(width * ratio))
    top, left = (height - roi_h) // 2, (width - roi_w) // 2
    # Scaled after the crop: converting the whole 1280x800 frame first took 8.3 ms a frame on the Pi, this 4.6.
    region = image[top : top + roi_h, left : left + roi_w] * scale
    valid = region[np.isfinite(region) & (region > 0.0)]
    # Not the single nearest pixel: one bad stereo match among ~160 000 flagged an obstacle every frame in an empty
    # field and the drone turned in place for 6 minutes (2026-12-08). A real obstacle fills far more than 1%.
    k = valid.size // 100
    distance = float(np.partition(valid, k)[k]) if valid.size else float("inf")
    return DepthResult(distance, distance < threshold_m)
