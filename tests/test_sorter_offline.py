"""Uji OFFLINE state machine sortir dengan robot TIRUAN (tanpa CoppeliaSim).
Memeriksa: urutan stop -> ambil -> letak sesuai warna -> jalan lagi, trajektori halus, fallback suction,
dan pencatatan CSV. Fisika tiruan sangat sederhana (balok = titik, sendi mengikuti perintah seketika).
Jalankan: python tests/test_sorter_offline.py"""
import sys, os, tempfile, csv
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from config import CFG
from kinematics import DobotKinematics
from classifier import ColorClassifier
from logger import CsvLogger
from sorter import SortingCell
import trajectory as tj

TRUTH = dict(s1=1, o1=0.0, bx=0.0, by=0.0, s2=-1, o2=0.35, s3=1, o3=-0.12, c=1,
             L1=0.135, L2=0.147, a=0.061, z0=0.09)          # SINTETIS, hanya untuk uji
LIM = np.array([[-1.57, 1.57], [-0.7, 1.5], [-1.2, 1.2], [-3.0, 3.0]])   # sintetis
RGB = {"red": (255, 0, 0), "green": (0, 255, 0), "blue": (0, 0, 255)}


class FakeRobot:
    """Antarmuka sama dengan Robot (hanya bagian yang dipakai SortingCell)."""
    def __init__(self, kin, signal_works=True, seed=0):
        self.kin, self.t, self._dt = kin, 0.0, 0.05
        self.q = np.zeros(4); self.v = 0.0; self.itv = 0.0; self.next_spawn = 1.0
        self.cubes, self.n, self.missed = [], 0, 0
        self.suction_mode, self.signal_works, self.sig_on = "auto", signal_works, False
        self.held, self.rng = None, np.random.default_rng(seed)
        self.attach_dbg, self._attached = "", None
        self.max_jump = 0.0; self.belt_moving_during_pick = False
        self.layout = {"/Conveyor": ([0.15, -0.19, 0.02], [0.7, 0.08, 0.04]),
                       "/ProxSensor": ([0.15, -0.25, 0.055], [0.01, 0.01, 0.01])}
        for name, phi, in [("red", 20), ("green", 50), ("blue", 80)]:
            self.layout[f"/Bin_{name}"] = ([0.22 * np.cos(np.radians(phi)), 0.22 * np.sin(np.radians(phi)), 0.01],
                                           [0.10, 0.10, 0.02])
    # --- waktu
    def sim_time(self): return self.t
    def dt(self): return self._dt
    def step(self, n=1):
        for _ in range(n):
            self.t += self._dt
            if self.itv > 0 and self.t >= self.next_spawn:
                col = ["red", "green", "blue"][int(self.rng.integers(3))]
                self.n += 1
                self.cubes.append({"h": self.n, "p": np.array([0.50, -0.19, 0.055]), "c": col})
                self.next_spawn = self.t + self.itv
            for c in self.cubes[:]:
                if self.held == c["h"]:
                    c["p"] = self.tip_position() - np.array([0, 0, 0.015])
                elif self.v != 0 and abs(c["p"][1] + 0.19) < 0.04 and 0.03 < c["p"][2] < 0.07:
                    c["p"][0] -= self.v * self._dt
                    if c["p"][0] <= -0.20:
                        self.missed += 1; self.cubes.remove(c)
            if self.sig_on and self.signal_works and self.held is None:
                tip = self.tip_position()
                for c in self.cubes:
                    if np.hypot(*(c["p"][:2] - tip[:2])) < 0.02 and abs(c["p"][2] + 0.015 - tip[2]) < 0.01:
                        self.held = c["h"]
    def wait(self, s):
        t0 = self.t
        while self.t - t0 < s - 1e-9: self.step()
    def settle(self, t_min=1.5, timeout=8.0, **kw): self.wait(t_min); return True
    # --- sendi
    def joint_limits(self): return LIM
    def joint_positions(self): return self.q.copy()
    def set_joints(self, q): self.q = np.array(q, float)
    def execute_joint_traj(self, t, Q):
        t0, prev = self.t, None
        if self.v != 0 and self.held is not None: self.belt_moving_during_pick = True
        for tk, qk in zip(t, Q):
            while self.t - t0 < tk - 1e-9: self.step()
            if prev is not None: self.max_jump = max(self.max_jump, np.abs(qk - prev).max())
            self.set_joints(qk); prev = qk
        self.step()
    def tip_position(self, ref="world"): return self.kin.fk(self.q)
    # --- aktuator / sensor
    def suction(self, on):
        self.sig_on = on
        if self.suction_mode == "attach":
            if on and self.held is None:
                tip = self.tip_position()
                for c in self.cubes:
                    if np.hypot(*(c["p"][:2] - tip[:2])) < 0.03: self.held = c["h"]
        if not on and self.held is not None:
            c = next(c for c in self.cubes if c["h"] == self.held)
            self.held = None
            for col in ("red", "green", "blue"):                  # jatuh ke wadah di bawahnya
                b = self.layout[f"/Bin_{col}"][0]
                if np.hypot(c["p"][0] - b[0], c["p"][1] - b[1]) < 0.05: c["p"][2] = 0.035
            if c["p"][2] > 0.04: c["p"][2] = 0.055                 # jatuh ke sabuk / lantai
    def set_suction_mode(self, m): self.suction_mode = m
    def conveyor_speed(self, v):
        if v == 0 and self.v != 0: self.stopped_at = self.t
        self.v = v
    def spawn_interval(self, s): self.itv = s
    def counters(self): return {"spawned": self.n, "missed": self.missed}
    def proximity_detect(self):
        return any(abs(c["p"][0] - 0.15) <= 0.015 and abs(c["p"][1] + 0.19) < 0.04 and c["p"][2] < 0.07 and self.held != c["h"] for c in self.cubes)
    def read_camera_rgb(self):
        img = np.full((64, 64, 3), 64, np.uint8)
        for c in self.cubes:
            cx = 32 + (c["p"][0] - 0.30) / 0.087 * 64
            lo, hi = int(max(0, cx - 11)), int(min(64, cx + 11))
            if hi > lo and c["p"][2] < 0.07: img[21:43, lo:hi] = RGB[c["c"]]
        return img
    # --- scene
    def position_of(self, path, ref="world"): return np.array(self.layout[path][0])
    def object_extent(self, path): return np.array(self.layout[path][1])
    def object_top_z(self, path): return float(self.layout[path][0][2] + self.layout[path][1][2] / 2)
    def object_position(self, h): return next(c["p"] for c in self.cubes if c["h"] == h).copy()
    def nearest_cube(self, xy, max_dist):
        best = min(((np.hypot(*(c["p"][:2] - np.asarray(xy))), c) for c in self.cubes), key=lambda x: x[0], default=None)
        return None if best is None or best[0] > max_dist else (best[1]["h"], best[1]["p"].copy(), best[1]["c"])


def test_trajectory():
    kin = DobotKinematics(TRUTH, LIM)
    t, Q = tj.movej([0, 0.2, 0.1, 0], [0.8, 0.6, 0.5, 0], 1.5, 0.05)
    v = np.abs(np.diff(Q, axis=0)).max() / 0.05
    assert np.allclose(Q[0], [0, 0.2, 0.1, 0]) and np.allclose(Q[-1], [0.8, 0.6, 0.5, 0])
    assert v <= 1.5 * 1.02, v
    p0 = kin.fk([0.3, 0.5, 0.3, 0]); p1 = p0 + [0, 0, -0.05]
    t, Q = tj.movel(kin, p0, p1, [0.3, 0.5, 0.3, 0], 0.15, 0.05)
    P = kin.fk(Q)
    assert np.abs(P[:, :2] - p0[:2]).max() < 1e-6 and np.allclose(P[-1], p1, atol=1e-6)   # garis lurus vertikal
    print(f"[trajektori] MoveJ vmax={v:.2f} rad/s, MoveL lurus: OK")


def run_session(signal_works, duration=200.0, spawn=14.0, speed=0.05):
    kin = DobotKinematics(TRUTH, LIM)
    r = FakeRobot(kin, signal_works)
    log = CsvLogger(tempfile.mkdtemp(), "test")
    cell = SortingCell(r, kin, ColorClassifier(), log, dict(CFG, suction_mode="auto", q3_min_rad=None), speed)   # robot tiruan: tanpa batas q3 efektif
    s = cell.run(duration, spawn)
    return r, log, s


def test_session(signal_works):
    r, log, s = run_session(signal_works)
    print(f"[sesi signal_works={signal_works}]", s)
    assert s["trials"] >= 10 and s["sorted_correct"] == s["trials"], s
    assert s["missed"] == 0 and s["classification_acc_pct"] == 100.0
    assert r.max_jump < 0.12, f"lonjakan sendi {r.max_jump:.3f} rad/step"          # gerak halus
    assert not r.belt_moving_during_pick, "konveyor harus berhenti selama ambil/letak"
    rows = list(csv.DictReader(open(log.path)))
    assert rows[-1]["trial"] == "SUMMARY" and len(rows) == s["trials"] + 1
    assert all(float(x["pos_err_mm"]) <= 5.0 for x in rows[:-1]), [x["pos_err_mm"] for x in rows[:-1]]
    return s


if __name__ == "__main__":
    test_trajectory()
    test_session(True)
    test_session(False)       # suction signal tidak mempan -> fallback attach
    print("SEMUA UJI OFFLINE STATE MACHINE LULUS")
