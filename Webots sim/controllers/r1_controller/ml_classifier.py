"""
Medicine identity classifier.

Split of responsibility, which is worth being able to defend in the viva:

  vision.py       measures geometry - centre, length, width, orientation.
                  Classical CV, because a rotated bounding box is an exact
                  measurement and a network would only approximate it.

  ml_classifier   answers "which medicine is this?" from the cropped strip.
                  That is a genuine pattern-recognition problem (print, colour,
                  blister layout), so it is the part that is learned.

Feature vector, 26 dimensions:
    16-bin hue histogram (weighted by saturation, so grey pixels do not vote)
     4  mean + std of saturation and value
     3  mean B, G, R
     3  aspect ratio, fill ratio, log pixel area

Two backends:
  * trained  - scikit-learn model saved by tools/train_classifier.py
  * fallback - nearest centroid over the catalogue colours in r1_config

The fallback means the controller runs correctly the first time you open the
world, with no dataset; training then measurably improves it on strips that
share a hue family.
"""

import os

import cv2
import numpy as np

import r1_config as cfg

MODEL_PATH = os.path.join(os.path.dirname(__file__), "model.npz")
FEATURE_DIM = 26
HUE_BINS = 16


def extract_features(crop_bgr, aspect=None, fill=None):
    """BGR crop -> fixed length feature vector."""
    f = np.zeros(FEATURE_DIM, dtype=np.float32)
    if crop_bgr is None or crop_bgr.size == 0:
        return f

    hsv = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[:, :, 0].astype(np.float32), hsv[:, :, 1].astype(np.float32), hsv[:, :, 2].astype(np.float32)

    strong = s > cfg.SAT_MIN
    if strong.sum() < 8:
        strong = np.ones_like(s, dtype=bool)

    hist, _ = np.histogram(h[strong], bins=HUE_BINS, range=(0, 180), weights=s[strong])
    total = hist.sum()
    f[:HUE_BINS] = hist / total if total > 0 else 0.0

    f[HUE_BINS + 0] = s[strong].mean() / 255.0
    f[HUE_BINS + 1] = s[strong].std() / 255.0
    f[HUE_BINS + 2] = v[strong].mean() / 255.0
    f[HUE_BINS + 3] = v[strong].std() / 255.0

    mean_bgr = crop_bgr.reshape(-1, 3)[strong.reshape(-1)].mean(axis=0) / 255.0
    f[HUE_BINS + 4:HUE_BINS + 7] = mean_bgr

    f[HUE_BINS + 7] = aspect if aspect is not None else 0.0
    f[HUE_BINS + 8] = fill if fill is not None else 0.0
    f[HUE_BINS + 9] = np.log1p(crop_bgr.shape[0] * crop_bgr.shape[1]) / 12.0
    return f


def features_from_detection(det):
    aspect = det.length / det.width if det.width > 1e-6 else 0.0
    box_area = 1.0
    if det.box_px is not None:
        xs, ys = det.box_px[:, 0], det.box_px[:, 1]
        box_area = max(1.0, (xs.max() - xs.min()) * (ys.max() - ys.min()))
    fill = min(1.0, det.pixel_area / box_area)
    return extract_features(det.crop, aspect=aspect / 8.0, fill=fill)


# ---------------------------------------------------------------------------


class Classifier:
    def __init__(self, model_path=MODEL_PATH):
        self.labels = list(cfg.MEDICINE_IDS)
        self.centroids = None
        self.sk_model = None
        self.backend = "fallback"
        self._load(model_path)
        if self.centroids is None:
            self.centroids = self._catalogue_centroids()

    # -- loading -----------------------------------------------------------
    def _load(self, path):
        if not os.path.exists(path):
            return
        try:
            data = np.load(path, allow_pickle=True)
            self.labels = [str(x) for x in data["labels"]]
            if "centroids" in data:
                self.centroids = data["centroids"]
                self.backend = "trained-centroid"
            if "sklearn_blob" in data:
                import pickle
                self.sk_model = pickle.loads(data["sklearn_blob"].tobytes())
                self.backend = "trained-sklearn"
        except Exception as exc:                                   # pragma: no cover
            print("[ml] could not load %s (%s) - using fallback" % (path, exc))

    def _catalogue_centroids(self):
        """Synthesise one prototype per medicine from its catalogue colour, so
        the classifier is usable before any data has been collected."""
        cents = []
        for mid in self.labels:
            meta = cfg.MEDICINES[mid]
            r, g, b = meta["colour"]
            patch = np.zeros((24, 48, 3), dtype=np.uint8)
            patch[:, :] = (int(b * 255), int(g * 255), int(r * 255))
            L, W = meta["size"][0], meta["size"][1]
            cents.append(extract_features(patch, aspect=(L / W) / 8.0, fill=1.0))
        return np.array(cents, dtype=np.float32)

    # -- inference ---------------------------------------------------------
    def predict(self, det):
        """Detection -> (medicine_id, confidence in 0..1)."""
        feat = features_from_detection(det)

        if self.sk_model is not None:
            try:
                proba = self.sk_model.predict_proba(feat.reshape(1, -1))[0]
                k = int(np.argmax(proba))
                return self.labels[k], float(proba[k])
            except Exception:                                      # pragma: no cover
                pass

        d = np.linalg.norm(self.centroids - feat.reshape(1, -1), axis=1)
        k = int(np.argmin(d))
        # Confidence from the margin between best and runner-up.
        order = np.argsort(d)
        if len(d) > 1 and d[order[1]] > 1e-9:
            conf = float(np.clip(1.0 - d[order[0]] / d[order[1]], 0.0, 1.0))
        else:
            conf = 1.0
        return self.labels[k], conf

    def verify(self, det, expected_id, threshold=0.15):
        """Return (accepted, predicted_id, confidence)."""
        pred, conf = self.predict(det)
        return (pred == expected_id and conf >= threshold), pred, conf
