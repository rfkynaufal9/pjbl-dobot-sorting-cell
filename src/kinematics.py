"""FK dan IK geometrik Dobot Magician -- ditulis sendiri (tanpa simIK/simOMPL).
Murni numpy: TIDAK memanggil simulator (simulator hanya lewat kelas Robot).

Kerangka: kerangka dunia, Dobot di origin, q1=0 menghadap +X, +Z ke atas (lihat 00_build_scene.py).

Model (lengan jajaran genjang Dobot => ujung selalu menghadap ke bawah):
  theta = s1*q1 + o1                         azimut bidang lengan
  alpha = s2*q2 + o2                         sudut lengan belakang (link 1) dari VERTIKAL
  phi   = s3*q3 + o3 + c*q2                  sudut lengan depan (link 2) dari HORIZONTAL (absolut)
  r = L1*sin(alpha) + L2*cos(phi) + a        jangkauan radial TCP dari sumbu q1
  z = z0 + L1*cos(alpha) + L2*sin(phi)       z0 = tinggi bahu - turun ujung suction
  p = [bx + r*cos(theta), by + r*sin(theta), z]

Konstanta (L1, L2, a, z0, offset sudut, tanda s*, kopling c, offset dasar bx,by) TIDAK diketik:
semuanya diestimasi dari data scene oleh src/calibration.py lalu disimpan ke data/dobot_params.json.
"""
import json
import numpy as np

PARAM_KEYS = ["s1", "o1", "bx", "by", "s2", "o2", "s3", "o3", "c", "L1", "L2", "a", "z0"]


def wrap_pi(x):
    return (np.asarray(x) + np.pi) % (2 * np.pi) - np.pi


class DobotKinematics:
    def __init__(self, params, limits=None):
        """params: dict PARAM_KEYS. limits: array (4,2) batas sendi [rad] dari scene (Robot.joint_limits())."""
        missing = [k for k in PARAM_KEYS if k not in params]
        if missing:
            raise KeyError(f"parameter kurang: {missing}")
        self.p = {k: float(params[k]) for k in PARAM_KEYS}
        self.limits = None if limits is None else np.asarray(limits, float)

    # ---------- simpan / muat ----------
    def save(self, path, extra=None):
        d = dict(self.p)
        if self.limits is not None:
            d["limits_rad"] = self.limits.tolist()
        if extra:
            d.update(extra)
        with open(path, "w") as f:
            json.dump(d, f, indent=2)

    @classmethod
    def load(cls, path):
        with open(path) as f:
            d = json.load(f)
        return cls(d, d.get("limits_rad"))

    # ---------- FK ----------
    def fk(self, q):
        """q: (>=3,) atau (N,>=3) [rad] -> posisi TCP (3,) atau (N,3) [m] di kerangka dunia."""
        Q = np.atleast_2d(np.asarray(q, float))
        p = self.p
        th = p["s1"] * Q[:, 0] + p["o1"]
        al = p["s2"] * Q[:, 1] + p["o2"]
        ph = p["s3"] * Q[:, 2] + p["o3"] + p["c"] * Q[:, 1]
        r = p["L1"] * np.sin(al) + p["L2"] * np.cos(ph) + p["a"]
        z = p["z0"] + p["L1"] * np.cos(al) + p["L2"] * np.sin(ph)
        P = np.stack([p["bx"] + r * np.cos(th), p["by"] + r * np.sin(th), z], axis=1)
        return P[0] if np.ndim(q) == 1 else P

    # ---------- IK ----------
    def _in_range(self, q, i):
        """Pilih representasi q+2*pi*k yang masuk batas sendi i; None bila tidak ada."""
        if self.limits is None:
            return float(wrap_pi(q))
        lo, hi = self.limits[i]
        for k in (0, -1, 1):
            c = q + 2 * np.pi * k
            if lo - 1e-9 <= c <= hi + 1e-9:
                return float(c)
        return None

    def ik_all(self, pos, q4=0.0):
        """Semua solusi analitik (maks. 2: siku atas/bawah). Tiap solusi: dict(q, in_limits)."""
        p = self.p
        x, y, z = np.asarray(pos, float)
        dx, dy = x - p["bx"], y - p["by"]
        rr = np.hypot(dx, dy)
        if rr < 1e-9:
            return []                                    # singular: tepat di atas sumbu q1
        th = np.arctan2(dy, dx)
        q1 = (th - p["o1"]) / p["s1"]
        Pr, Pz = rr - p["a"], z - p["z0"]                # titik pergelangan pada bidang lengan
        L1, L2 = p["L1"], p["L2"]
        D = (Pr ** 2 + Pz ** 2 - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)
        if abs(D) > 1 + 1e-12:
            return []                                    # di luar jangkauan
        D = float(np.clip(D, -1.0, 1.0))
        sols = []
        for sgn in (-1.0, 1.0):
            delta = sgn * np.arccos(D)                   # delta = phi - psi1
            psi1 = np.arctan2(Pz, Pr) - np.arctan2(L2 * np.sin(delta), L1 + L2 * np.cos(delta))
            phi = psi1 + delta
            alpha = np.pi / 2 - psi1
            q2 = (alpha - p["o2"]) / p["s2"]
            q2w = self._in_range(q2, 1)
            q1w = self._in_range(q1, 0)
            ok = q1w is not None and q2w is not None
            q2u = q2w if q2w is not None else float(wrap_pi(q2))
            q1u = q1w if q1w is not None else float(wrap_pi(q1))
            q3 = (phi - p["o3"] - p["c"] * q2u) / p["s3"]
            q3w = self._in_range(q3, 2)
            ok = ok and q3w is not None
            q3u = q3w if q3w is not None else float(wrap_pi(q3))
            sols.append({"q": np.array([q1u, q2u, q3u, q4]), "in_limits": bool(ok)})
        return sols

    def ik(self, pos, q4=0.0, q_ref=None):
        """Solusi IK terbaik yang berada dalam batas sendi. q_ref (opsional): pilih yang terdekat.
        Raise ValueError bila di luar jangkauan / batas sendi."""
        sols = [s for s in self.ik_all(pos, q4) if s["in_limits"]]
        if not sols:
            raise ValueError(f"IK tidak ada solusi (di luar jangkauan atau batas sendi): {np.round(pos, 4)}")
        if q_ref is not None:
            sols.sort(key=lambda s: np.linalg.norm(s["q"][:3] - np.asarray(q_ref)[:3]))
        return sols[0]["q"]

    def reachable(self, pos):
        return any(s["in_limits"] for s in self.ik_all(pos))
