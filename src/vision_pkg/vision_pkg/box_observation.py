"""Associate a can with the marker on the front of its box in one RGB frame."""

import cv2
import numpy as np


def box_regions(image):
    """Find the box region above each independently readable 60 mm marker."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        corners, ids, _ = cv2.aruco.ArucoDetector(dictionary).detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary)
    regions = {}
    h, w = gray.shape
    for marker in (23, 24):
        matches = np.flatnonzero(ids == marker)
        if len(matches) != 1:
            continue
        quad = corners[matches[0]].reshape(4, 2)
        side = np.linalg.norm(quad - np.roll(quad, 1, axis=0), axis=1).mean()
        if side < 16:
            continue
        x, y = quad.mean(axis=0)
        regions[marker] = (max(0, int(x - 2.2 * side)), max(0, int(y - 4.5 * side)),
                           min(w, int(x + 2.2 * side)), min(h, int(y + .25 * side)))
    return regions


def can_feet(image, detect):
    """Find can bottom centres before using any marker information."""
    detections = detect(image)
    if detections:
        return [((d.x1 + d.x2) / 2, d.y2) for d in detections], 'full'

    # Overlap the four views so a can at an internal edge can be seen whole.
    h, w = image.shape[:2]
    crop_w, crop_h = (2 * w + 2) // 3, (2 * h + 2) // 3
    feet = []
    for y in (0, h - crop_h):
        for x in (0, w - crop_w):
            for d in detect(image[y:y + crop_h, x:x + crop_w]):
                if ((x > 0 and d.x1 <= 1) or (x + crop_w < w and d.x2 >= crop_w - 1)
                        or (y > 0 and d.y1 <= 1) or (y + crop_h < h and d.y2 >= crop_h - 1)):
                    continue
                feet.append((x + (d.x1 + d.x2) / 2, y + d.y2))
    return feet, 'crop'


def observe_frame(image, detect):
    """Detect the can, then read the marker of its supporting box in the same frame."""
    feet, method = can_feet(image, detect)
    if not feet:
        return None, 'no_target'
    regions = box_regions(image)
    matches = {marker for marker, (left, top, right, bottom) in regions.items()
               for x, y in feet if left <= x < right and top <= y < bottom}
    if len(matches) == 1:
        return matches.pop(), method
    return None, 'ambiguous' if matches else 'target_without_marker'


def box_decision(votes):
    """Require four agreeing frames and no contrary or ambiguous evidence."""
    if 'ambiguous' not in votes:
        for marker, other in ((23, 24), (24, 23)):
            if votes.count(marker) >= 4 and other not in votes:
                return marker
    return None
