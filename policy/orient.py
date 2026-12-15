"""Rotation of a part in the image, from its outline.

The outer contour is turned into a radius profile r(angle) around the part centre. The flats
of each part show up as dips in that profile, with a symmetry that depends on the part:
    base       one flat side          -> period 360 deg (Fourier harmonic 1)
    ring       two parallel flats     -> period 180 deg (harmonic 2)
    hex        six sides              -> period  60 deg (harmonic 6)
The returned angle is the image direction (deg, 0 = +u/right, 90 = +v/down) from the centre
to the middle of a flat, reduced to [0, period).
For base_ring and assembled the outline is the base plate, so the base rule applies.
"""
import cv2
import numpy as np

HARMONIC = {"base": 1, "ring": 2, "hex": 6, "base_ring": 1, "assembled": 1}


def outline(gray, box, pad=12):
    """Outer contour of the dark part inside the box, in full-image pixels."""
    H, W = gray.shape
    x, y, w, h = box
    x0, y0 = max(0, x - pad), max(0, y - pad)
    x1, y1 = min(W, x + w + pad), min(H, y + h + pad)
    crop = gray[y0:y1, x0:x1]
    bg = cv2.medianBlur(gray, 151)[y0:y1, x0:x1]
    dark = (cv2.subtract(bg, crop) > 28).astype(np.uint8)
    dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    cnts, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea)[:, 0, :].astype(float)
    return c + [x0, y0]


def hole_centre(gray, box, c):
    """Centre of the bright hole inside the outline (the base's threaded hole)."""
    mask = np.zeros(gray.shape, np.uint8)
    cv2.drawContours(mask, [c.astype(np.int32)], -1, 1, -1)
    mask = cv2.erode(mask, np.ones((9, 9), np.uint8))
    bg = cv2.medianBlur(gray, 151)
    bright = ((cv2.subtract(bg, gray) <= 28) & (mask > 0)).astype(np.uint8)
    n, _, st, cen = cv2.connectedComponentsWithStats(bright)
    if n < 2:
        return None
    i = 1 + int(np.argmax(st[1:, 4]))
    return cen[i] if st[i, 4] > 30 else None


def orient(gray, box, cls):
    """-> (centre_u, centre_v, angle_deg, period_deg, quality) or None.
    quality = strength of the flat signal relative to the radius (0 = round, no angle)."""
    c = outline(gray, box)
    if c is None or len(c) < 30:
        return None
    m = cv2.moments(c.astype(np.float32))
    if m["m00"] == 0:
        return None
    cu, cv_ = m["m10"] / m["m00"], m["m01"] / m["m00"]
    if HARMONIC[cls] == 1:
        # around its own centroid the outline has no first harmonic: use the hole as centre,
        # which is also the insertion axis
        h = hole_centre(gray, box, c)
        if h is not None:
            cu, cv_ = float(h[0]), float(h[1])
    th = np.arctan2(c[:, 1] - cv_, c[:, 0] - cu)
    r = np.hypot(c[:, 0] - cu, c[:, 1] - cv_)
    # resample on a uniform angle grid so long and short contour pieces weigh the same
    order = np.argsort(th)
    grid = np.linspace(-np.pi, np.pi, 360, endpoint=False)
    rr = np.interp(grid, th[order], r[order], period=2 * np.pi)
    k = HARMONIC[cls]
    z = np.sum(rr * np.exp(-1j * k * grid)) / len(grid)
    # a flat is a dip in r: its direction is where the k-th harmonic is at its minimum
    phase = np.angle(z)                      # r ~ |z| cos(k*t + phase) -> max at t = -phase/k
    t_min = (-phase + np.pi) / k             # minimum
    period = 360 / k
    ang = float(np.degrees(t_min) % period)
    quality = float(2 * abs(z) / rr.mean())
    return cu, cv_, ang, period, quality
