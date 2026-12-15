"""Klasifikasi warna balok dari citra vision sensor: nearest centroid pada kromatisitas (r,g,b)/(r+g+b).
Murni numpy (tidak memanggil simulator).

Piksel balok = piksel jenuh (max-min besar) agar sabuk/lantai abu-abu tidak ikut dihitung.
Centroid:
  - dari sampel (50 per kelas dari Tahap 3):  ColorClassifier.from_samples_json("data/color_samples.json")
    format JSON: {"red": [[r,g,b], ...], "green": [...], "blue": [...]}  (rata-rata piksel balok per sampel)
  - tanpa file sampel: centroid default warna murni (hanya agar pipeline bisa jalan; ganti dgn hasil Tahap 3).
"""
import json
import numpy as np

DEFAULT = {"red": (1, 0, 0), "green": (0, 1, 0), "blue": (0, 0, 1)}


def chroma(rgb):
    rgb = np.asarray(rgb, float)
    return rgb / max(rgb.sum(), 1e-9)


class ColorClassifier:
    def __init__(self, centroids=None, sat_min=60, val_min=40, min_cov=0.03):
        c = DEFAULT if centroids is None else centroids
        self.labels = list(c)
        self.C = np.array([chroma(c[k]) for k in self.labels])
        self.sat_min, self.val_min, self.min_cov = sat_min, val_min, min_cov

    @classmethod
    def from_samples(cls, samples, **kw):
        return cls({k: np.mean([chroma(s) for s in v], axis=0) for k, v in samples.items()}, **kw)

    @classmethod
    def from_samples_json(cls, path, **kw):
        with open(path) as f:
            return cls.from_samples(json.load(f), **kw)

    def predict_feature(self, rgb):
        """Label untuk satu sampel (r,g,b rata-rata piksel balok) -- dipakai evaluasi confusion matrix."""
        f = chroma(rgb)
        return self.labels[int(np.argmin(np.linalg.norm(self.C - f, axis=1)))]

    def mask(self, img):
        img = np.asarray(img).astype(int)
        mx, mn = img.max(2), img.min(2)
        return (mx - mn >= self.sat_min) & (mx >= self.val_min)

    def classify(self, img):
        """Return (label, coverage). coverage = fraksi piksel balok; label None bila < min_cov."""
        m = self.mask(img)
        cov = float(m.mean())
        if cov < self.min_cov:
            return None, cov
        f = chroma(np.asarray(img)[m].mean(0))
        return self.labels[int(np.argmin(np.linalg.norm(self.C - f, axis=1)))], cov
