"""
Perception for R1.

Job of this module, in the words the project uses:
    "Where exactly is the medicine, what are its dimensions, and how is it
     oriented?"

The database already answered "which bin"; this answers everything the grasp
planner needs about the actual physical pose, because a strip that is nominally
in bin B14 is never perfectly centred or perfectly square to the shelf.

Geometry comes from classical CV (segment -> contour -> minimum-area rectangle).
That is deliberate: a rotated bounding box is an exact, calibrated measurement,
whereas a learned regressor would only approximate it.  Identity - "is this
actually MED-104?" - is the part that genuinely needs learning, and that lives
in ml_classifier.py.

Orientation is taken from the corners returned by cv2.boxPoints rather than from
the angle field of minAreaRect, because that field's range changed between
OpenCV versions.  The longest edge of the box is unambiguous in every version.
"""

import math

import cv2
import numpy as np

import r1_config as cfg
import hand_eye


class Detection:
    """One strip, measured in world units."""

    __slots__ = ("x", "y", "length", "width", "yaw", "pixel_area",
                 "centre_px", "box_px", "crop")

    def __init__(self, x, y, length, width, yaw, pixel_area, centre_px, box_px, crop):
        self.x = x
        self.y = y
        self.length = length
        self.width = width
        self.yaw = yaw
        self.pixel_area = pixel_area
        self.centre_px = centre_px
        self.box_px = box_px
        self.crop = crop

    def __repr__(self):
        return ("Detection(x=%.4f y=%.4f L=%.1fmm W=%.1fmm yaw=%.1fdeg)"
                % (self.x, self.y, self.length * 1000, self.width * 1000,
                   math.degrees(self.yaw)))


def image_from_camera(camera):
    """Webots camera -> BGR numpy array.  getImage() hands back BGRA bytes."""
    raw = camera.getImage()
    if raw is None:
        return None
    h, w = camera.getHeight(), camera.getWidth()
    arr = np.frombuffer(raw, dtype=np.uint8).reshape((h, w, 4))
    return np.ascontiguousarray(arr[:, :, :3])


def _roi_mask(shape, roi_polygon):
    if roi_polygon is None:
        return None
    roi = np.zeros(shape[:2], dtype=np.uint8)
    pts = np.array(roi_polygon, dtype=np.int32).reshape((-1, 1, 2))
    cv2.fillPoly(roi, [pts], 255)
    return roi


def segment(bgr, roi_polygon=None, close=True):
    """Binary mask of candidate strips.

    Segments by difference from the bin floor rather than by absolute colour.

    The earlier version thresholded on saturation alone, which assumed the floor
    was a dull grey.  The moment the bins became the saturated blue of the real
    pharmacy, the entire floor passed the threshold and every bin was measured
    as one 184 x 114 mm "strip".  Absolute colour thresholds encode an
    assumption about the background; measuring distance from whatever the
    background actually is does not.

    The floor dominates the region by area, so its colour is the per-channel
    median.  Anything far enough from that median in CIE Lab - where distance
    tracks perceived difference - is a candidate object, whatever colour the
    bins happen to be.

    `close` fills the small holes that print and glare leave in the middle of a
    strip.  The cost is that it also bridges a narrow gap between two strips
    lying side by side, welding them into one blob, so the split retry in
    detect_strips turns it off.
    """
    roi = _roi_mask(bgr.shape, roi_polygon)
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)

    sample = lab[roi > 0] if roi is not None else lab.reshape(-1, 3)
    if sample.size:
        background = np.median(sample.reshape(-1, 3), axis=0)
        dist = np.linalg.norm(lab.astype(np.float32) - background, axis=2)
        mask = (dist > cfg.BG_DIST_MIN).astype(np.uint8) * 255
    else:
        mask = np.zeros(bgr.shape[:2], dtype=np.uint8)

    if roi is not None:
        mask = cv2.bitwise_and(mask, roi)
        covered = cv2.countNonZero(mask) / max(1, cv2.countNonZero(roi))
        # If almost everything differs from the "background", the median landed
        # on an object rather than the floor.  Fall back to the absolute gate.
        if covered > 0.60:
            hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
            mask = cv2.bitwise_and(
                cv2.inRange(hsv, (0, cfg.SAT_MIN, cfg.VAL_MIN), (179, 255, 255)),
                roi)

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    if close:
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def _long_short_edges(box):
    """From 4 ordered corners, return (long_vec, long_len_px, short_len_px)."""
    e0 = box[1] - box[0]
    e1 = box[2] - box[1]
    l0, l1 = float(np.linalg.norm(e0)), float(np.linalg.norm(e1))
    if l0 >= l1:
        return e0, l0, l1
    return e1, l1, l0


def detect_strips(bgr, cam_x, cam_y, plane_z, roi_polygon=None, min_area=None,
                  allow_split=True, expected_size=None):
    """Find every strip in the image and measure it in metres.

    Returns a list of Detection, sorted by distance from the image centre so the
    first entry is the one the gantry is parked over.

    If the straightforward pass finds nothing usable but there is clearly
    something in the bin, one retry runs on an eroded mask.  Two strips lying
    against each other merge into a single blob that is neither strip-shaped nor
    well filled, so it is correctly rejected; eroding pulls them apart, and the
    known erosion radius is added back so the reported dimensions stay honest.
    """
    if min_area is None:
        min_area = cfg.MIN_BLOB_PX

    # No real strip covers more than a third of a compartment.
    roi = _roi_mask(bgr.shape, roi_polygon)
    max_area = (cv2.countNonZero(roi) * cfg.MAX_BLOB_ROI_FRAC
                if roi is not None else bgr.shape[0] * bgr.shape[1] * 0.25)

    mask = segment(bgr, roi_polygon)
    out = _measure(mask, cam_x, cam_y, plane_z, bgr, min_area, 0.0,
                   max_area=max_area)

    # Split when nothing was found at all, or when everything found is far too
    # wide to be a single strip - the signature of two strips lying against
    # each other and being measured as one object.
    need_split = not out
    if out and expected_size is not None:
        need_split = not any(abs(d.width - expected_size[1]) < 0.006 for d in out)

    if need_split and allow_split and cv2.countNonZero(mask) > min_area:
        alt = []
        # Stage 1: the blob may only be joined because closing bridged the gap.
        raw = segment(bgr, roi_polygon, close=False)
        alt = _measure(raw, cam_x, cam_y, plane_z, bgr, min_area, 0.0,
                       max_area=max_area)

        # Stage 2: genuinely touching strips.  Erode to break the contact, then
        # add the erosion radius back so the reported size is still the strip's.
        if _still_merged(alt, expected_size):
            for r in (2, 3, 4, 5):
                k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
                cand = _measure(cv2.erode(raw, k), cam_x, cam_y, plane_z, bgr,
                                int(min_area * 0.4), float(r),
                                max_area=max_area)
                if not _still_merged(cand, expected_size):
                    alt = cand
                    break

        if alt and (not out or not _still_merged(alt, expected_size)):
            out = alt

        # Stage 3: two identical strips lying perfectly flush form a solid
        # rectangle with no neck, so no amount of eroding will separate them -
        # there is simply no gap in the mask to exploit.  What there is, is
        # arithmetic: a blob the right length and an exact multiple of the right
        # width is n strips side by side, and cutting it into n equal slices
        # recovers usable grasp poses.
        if expected_size is not None and _still_merged(out, expected_size):
            for d in list(out):
                pieces = _slice_blob(d, expected_size)
                if pieces:
                    out = pieces
                    break

    cu, cv_ = cfg.CAM_WIDTH / 2.0, cfg.CAM_HEIGHT / 2.0
    out.sort(key=lambda d: (d.centre_px[0] - cu) ** 2 + (d.centre_px[1] - cv_) ** 2)
    return out


def _slice_blob(det, expected_size, length_tol=0.010, width_tol=0.007):
    """Cut a blob that is n strips wide into n Detections.

    Returns [] unless the blob's long side matches one strip's length and its
    short side is close to an integer multiple (2 or 3) of one strip's width -
    the only case where slicing is justified rather than guessed.
    """
    exp_l, exp_w = expected_size[0], expected_size[1]
    if abs(det.length - exp_l) > length_tol:
        return []
    n = int(round(det.width / exp_w))
    if n < 2 or n > 3 or abs(det.width - n * exp_w) > width_tol * n:
        return []

    # Short axis is perpendicular to the strip's long axis.
    sx, sy = -math.sin(det.yaw), math.cos(det.yaw)
    piece_w = det.width / n
    pieces = []
    for i in range(n):
        offset = (i - (n - 1) / 2.0) * piece_w
        pieces.append(Detection(
            x=det.x + sx * offset, y=det.y + sy * offset,
            length=det.length, width=piece_w, yaw=det.yaw,
            pixel_area=det.pixel_area / n,
            centre_px=det.centre_px, box_px=det.box_px, crop=det.crop))
    return pieces


def _still_merged(dets, expected_size):
    """True if no detection is anywhere near the width one strip should have."""
    if not dets:
        return True
    if expected_size is None:
        return False
    return not any(abs(d.width - expected_size[1]) < 0.006 for d in dets)


def _measure(mask, cam_x, cam_y, plane_z, bgr, min_area, grow_px, border_px=3,
             max_area=None):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    scale = cfg.metres_per_pixel(cfg.CAM_Z - plane_z)
    h, w = mask.shape[:2]
    out = []

    for contour in contours:
        area = cv2.contourArea(contour)
        if area < min_area:
            continue

        # A blob far bigger than any strip is the container, not its contents.
        # Cheap, decisive, and independent of how the segmentation went wrong.
        if max_area is not None and area > max_area:
            continue

        rect = cv2.minAreaRect(contour)
        box = cv2.boxPoints(rect).astype(np.float32)

        # A strip running off the edge of the frame is only partly visible, so
        # its centre and its length are both wrong.  Reaching for a measurement
        # like that would miss, so it is dropped rather than trusted - the
        # gantry can always shift over and look again.
        if (box[:, 0].min() < border_px or box[:, 1].min() < border_px
                or box[:, 0].max() > w - 1 - border_px
                or box[:, 1].max() > h - 1 - border_px):
            continue

        long_vec, long_px, short_px = _long_short_edges(box)
        if short_px < 1e-6:
            continue

        # Reject blobs that are not strip-shaped at all (two strips touching,
        # a reflection, a bin wall clipped by the ROI, ...).
        aspect = long_px / short_px
        if not (1.15 < aspect < 8.0):
            continue
        # A minimum-area rectangle should be mostly filled by its contour.
        if area < 0.55 * long_px * short_px:
            continue

        (u, v) = rect[0]
        wx, wy = hand_eye.pixel_to_world(u, v, cam_x, cam_y, plane_z)
        yaw = hand_eye.pixel_dir_to_world_yaw(float(long_vec[0]), float(long_vec[1]))

        out.append(Detection(
            x=wx, y=wy,
            length=(long_px + 2 * grow_px) * scale,
            width=(short_px + 2 * grow_px) * scale,
            yaw=yaw,
            pixel_area=float(area),
            centre_px=(float(u), float(v)),
            box_px=box,
            crop=_crop(bgr, box, pad=int(grow_px) + 2),
        ))

    return out


def _crop(bgr, box, pad=2):
    """Axis-aligned crop around a detection, for the classifier."""
    xs, ys = box[:, 0], box[:, 1]
    x0 = max(0, int(xs.min()) - pad)
    x1 = min(bgr.shape[1], int(xs.max()) + pad)
    y0 = max(0, int(ys.min()) - pad)
    y1 = min(bgr.shape[0], int(ys.max()) + pad)
    if x1 - x0 < 2 or y1 - y0 < 2:
        return None
    return bgr[y0:y1, x0:x1].copy()


def match_expected(detections, expected_size, size_tol=0.008):
    """Pick the detection whose measured dimensions best match the catalogue.

    Two medicines sharing a bin row can look similar from above; comparing the
    measured length and width against the expected ones is a cheap, physical
    cross-check that runs before the learned classifier and catches gross
    mistakes on its own.
    """
    exp_l, exp_w = expected_size[0], expected_size[1]
    best, best_err = None, None
    for d in detections:
        err = abs(d.length - exp_l) + abs(d.width - exp_w)
        if best_err is None or err < best_err:
            best, best_err = d, err
    if best is None:
        return None, None
    ok = (abs(best.length - exp_l) < size_tol * 2 and abs(best.width - exp_w) < size_tol)
    return best, ok


def annotate(bgr, detections, roi_polygon=None):
    """Debug overlay - saved by the controller when a pick fails."""
    out = bgr.copy()
    if roi_polygon is not None:
        pts = np.array(roi_polygon, dtype=np.int32).reshape((-1, 1, 2))
        cv2.polylines(out, [pts], True, (60, 60, 255), 1)
    for i, d in enumerate(detections):
        cv2.drawContours(out, [d.box_px.astype(np.int32)], 0, (0, 255, 0), 2)
        u, v = int(d.centre_px[0]), int(d.centre_px[1])
        cv2.drawMarker(out, (u, v), (0, 255, 255), cv2.MARKER_CROSS, 12, 2)
        cv2.putText(out, "%d: %.0fx%.0fmm %.0fdeg"
                    % (i, d.length * 1000, d.width * 1000, math.degrees(d.yaw)),
                    (u + 10, v - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
    return out
