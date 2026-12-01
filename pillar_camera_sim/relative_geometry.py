"""Relative monocular geometry without a calibrated focal length (no ROS imports)."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Observation:
    width: int
    height: int
    separation_px: float
    offset_px: float


def observation_from_detections(payload, min_separation_px=10.0):
    """Validate two distinct, horizontally separated bboxes in the same frame."""
    width = int(payload['image_width'])
    height = int(payload['image_height'])
    boxes = payload['boxes']
    if width <= 0 or height <= 0 or not isinstance(boxes, list) or len(boxes) != 2:
        raise ValueError('Exactly two pillars in a valid image are required')
    validated = []
    for box in boxes:
        if not isinstance(box, dict):
            raise ValueError('Invalid pillar entry')
        x1, y1, x2, y2 = map(float, box['bbox'])
        if not all(math.isfinite(v) for v in (x1, y1, x2, y2)):
            raise ValueError('Non-finite bbox')
        # A horizontally clipped pillar has an unreliable center.
        if not (0 < x1 < x2 < width and 0 <= y1 < y2 <= height):
            raise ValueError('Invalid or horizontally clipped bbox')
        validated.append((x1, x2, (x1 + x2) / 2.0))
    left, right = sorted(validated, key=lambda box: box[2])
    separation = right[2] - left[2]
    if left[1] >= right[0] or separation < min_separation_px:
        raise ValueError('Pillars overlap or are too close in the image')
    offset = (left[2] + right[2]) / 2.0 - width / 2.0
    return Observation(width, height, separation, offset)


def estimate_relative(reference, current, initial_distance_m=0.0, pillar_spacing_m=0.0):
    """Positive forward = toward pillars; positive right = camera moves right.

    Requires unchanged orientation, lens settings and image dimensions, and
    approximately equal pillar depths. Zero metric scale means unavailable.
    """
    if (reference.width, reference.height) != (current.width, current.height):
        raise ValueError('Image resolution changed; reset reference')
    if not all(math.isfinite(x) and x >= 0 for x in (initial_distance_m, pillar_spacing_m)):
        raise ValueError('Metric scales must be finite and non-negative')
    if not all(math.isfinite(o.separation_px) and o.separation_px > 0
               and math.isfinite(o.offset_px) for o in (reference, current)):
        raise ValueError('Invalid pillar centers')
    ratio = reference.separation_px / current.separation_px
    approach = 1.0 - ratio
    right_ratio = (reference.offset_px / reference.separation_px
                   - current.offset_px / current.separation_px)
    return {
        'range_ratio': ratio,
        'approach_ratio': approach,
        'right_ratio': right_ratio,
        'forward_m': initial_distance_m * approach if initial_distance_m > 0 else None,
        'right_m': pillar_spacing_m * right_ratio if pillar_spacing_m > 0 else None,
        'current_range_m': initial_distance_m * ratio if initial_distance_m > 0 else None,
    }
