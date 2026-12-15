"""SATU-SATUNYA kelas yang memanggil simulator (arsitektur teach pendant MP3).
Modul lain hanya memanggil method kelas ini.
Kerangka kinematika = kerangka dunia: Dobot di origin, q1=0 menghadap +X, +Z ke atas."""
import numpy as np
from coppeliasim_zmqremoteapi_client import RemoteAPIClient


class Robot:
    def __init__(self, cfg):
        self.cfg = cfg
        self.client = RemoteAPIClient()
        self.sim = self.client.require("sim")
        self.sim.setStepping(True)
        self._cache = {}
        self.joints = [self.handle(p) for p in cfg["joints"]]
        # Temuan 16_diag_stopped_edit.py: maxVel bawaan motor2/motor3 = 0.384 rad/s membuat sendi tampak "macet"
        # (q3 tidak mengikuti perintah). Dinaikkan sebelum simulasi dimulai; jelaskan di laporan.
        mv = cfg.get("joint_maxvel")
        if mv:
            for j in self.joints:
                self.sim.setObjectFloatParam(j, self.sim.jointfloatparam_maxvel, float(mv))
        self.suction_mode = cfg.get("suction_mode", "auto")   # "signal" | "attach" | "auto"
        self._attached = None
        self.attach_dbg = ""

    def handle(self, path):
        if path not in self._cache:
            self._cache[path] = self.sim.getObject(path)
        return self._cache[path]

    # ---------- simulasi & waktu ----------
    def start(self): self.sim.startSimulation()
    def stop(self): self.sim.stopSimulation()
    def sim_time(self): return self.sim.getSimulationTime()
    def dt(self): return self.sim.getSimulationTimeStep()

    def step(self, n=1):
        for _ in range(n):
            self.sim.step()

    def wait(self, seconds):
        t0 = self.sim_time()
        while self.sim_time() - t0 < seconds:
            self.sim.step()

    # ---------- geometri dari scene (BUKAN hardcode) ----------
    def joint_limits(self):
        lim = []
        for j in self.joints:
            _, (lo, rng) = self.sim.getJointInterval(j)
            lim.append((lo, lo + rng))
        return np.array(lim)

    def joint_positions(self):
        return np.array([self.sim.getJointPosition(j) for j in self.joints])

    def position_of(self, path, ref="world"):
        r = self.sim.handle_world if ref == "world" else self.handle(ref)
        return np.array(self.sim.getObjectPosition(self.handle(path), r))

    def tip_position(self, ref="world"):
        """Posisi TCP dari simulator -- pembanding untuk FK buatanmu."""
        return self.position_of(self.cfg["tip"], ref)

    def pivot_positions(self, ref="world"):
        return {p: self.position_of(p, ref) for p in self.cfg["pivots"]}

    # ---------- gerak ----------
    def set_joints(self, q):
        for j, qi in zip(self.joints, q):
            self.sim.setJointTargetPosition(j, float(qi))

    def jog(self, idx, delta):
        q = self.joint_positions()
        q[idx] += delta
        lo, hi = self.joint_limits().T
        q = np.clip(q, lo, hi)
        self.set_joints(q)
        return q

    def settle(self, t_min=1.5, timeout=8.0, drift_tol=3e-4, window=0.3):
        """Tunggu >= t_min detik simulasi (mekanisme jajaran genjang butuh waktu), lalu anggap diam bila
        fluktuasi tiap sendi dalam jendela `window` detik < drift_tol rad (toleran terhadap getar kecil).
        Simpan fluktuasi terakhir di self.last_span. True bila diam sebelum timeout."""
        t0 = self.sim_time()
        while self.sim_time() - t0 < t_min:
            self.sim.step()
        hist = []
        self.last_span = float("inf")
        while self.sim_time() - t0 < timeout:
            self.sim.step()
            t = self.sim_time()
            hist.append((t, self.joint_positions()))
            while hist[0][0] < t - window - 1e-6:
                hist.pop(0)
            if t - hist[0][0] >= 0.8 * window:
                self.last_span = float(np.ptp(np.array([h[1] for h in hist]), axis=0).max())
                if self.last_span < drift_tol:
                    return True
        return False

    def move_and_settle(self, q, timeout=6.0):
        """Perintah sendi lalu tunggu diam. Return (q_aktual, tip_dunia, diam?) dibaca pada step yang sama."""
        self.set_joints(q)
        ok = self.settle(timeout)
        return self.joint_positions(), self.tip_position(), ok

    def execute_joint_traj(self, t, Q):
        t0 = self.sim_time()
        for tk, qk in zip(t, Q):
            while self.sim_time() - t0 < tk:
                self.sim.step()
            self.set_joints(qk)
        self.sim.step()

    # ---------- aktuator & sensor ----------
    def suction(self, on):
        """Signal suction bawaan model. Mode "attach": balok terdekat di bawah ujung di-parent-kan ke TCP
        (suction virtual) -- dipakai bila signal tidak mempan di scene-mu."""
        self.sim.setInt32Signal(self.cfg["suction_signal"], 1 if on else 0)
        if self.suction_mode == "attach":
            if on and self._attached is None:
                tip = self.tip_position()
                c = self.nearest_cube(tip[:2], 0.03)
                self.attach_dbg = "no_cube_within_3cm" if c is None else \
                    f"dz_tip_vs_top={1000 * (tip[2] - c[1][2] - self.cfg['block_size'] / 2):.1f}mm"
                if c is not None and abs(c[1][2] + self.cfg["block_size"] / 2 - tip[2]) < 0.02:
                    self._attach(c[0])
            elif not on and self._attached is not None:
                self._detach()

    def _attach(self, h):
        self.sim.setObjectInt32Param(h, self.sim.shapeintparam_static, 1)
        self.sim.setObjectInt32Param(h, self.sim.shapeintparam_respondable, 0)   # jangan menabrak cup/lengan saat dibawa
        self.sim.setObjectParent(h, self.handle(self.cfg["tip"]), True)
        self._attached = h

    def _detach(self):
        h, self._attached = self._attached, None
        self.sim.setObjectParent(h, -1, True)
        self.sim.setObjectInt32Param(h, self.sim.shapeintparam_respondable, 1)
        self.sim.setObjectInt32Param(h, self.sim.shapeintparam_static, 0)
        try: self.sim.resetDynamicObject(h)
        except Exception: pass

    def set_suction_mode(self, mode):
        self.suction_mode = mode

    # ---------- ukuran objek & balok (dibaca dari scene) ----------
    def object_extent(self, path):
        """Ukuran bounding box (dx, dy, dz) [m]."""
        s, h = self.sim, self.handle(path)
        lo = [s.getObjectFloatParam(h, k) for k in (s.objfloatparam_objbbox_min_x,
              s.objfloatparam_objbbox_min_y, s.objfloatparam_objbbox_min_z)]
        hi = [s.getObjectFloatParam(h, k) for k in (s.objfloatparam_objbbox_max_x,
              s.objfloatparam_objbbox_max_y, s.objfloatparam_objbbox_max_z)]
        return np.array(hi) - np.array(lo)

    def object_top_z(self, path):
        """Tinggi permukaan atas objek di dunia [m] (objek tidak dimiringkan)."""
        s, h = self.sim, self.handle(path)
        return float(self.position_of(path)[2] + s.getObjectFloatParam(h, s.objfloatparam_objbbox_max_z))

    def object_position(self, h):
        return np.array(self.sim.getObjectPosition(h, self.sim.handle_world))

    def find_cubes(self):
        """[(handle, alias)] semua balok yang ada di scene."""
        pre, out = self.cfg.get("cube_prefix", "cube_"), []
        for h in self.sim.getObjectsInTree(self.sim.handle_scene, self.sim.object_shape_type, 0):
            a = self.sim.getObjectAlias(h)
            if a.startswith(pre):
                out.append((h, a))
        return out

    def nearest_cube(self, xy, max_dist):
        """(handle, posisi, warna_sebenarnya) balok terdekat ke xy dalam max_dist, atau None.
        Warna sebenarnya dari alias: dipakai HANYA untuk log/verifikasi, tidak untuk mengendalikan robot."""
        best = None
        for h, a in self.find_cubes():
            p = self.object_position(h)
            d = float(np.hypot(p[0] - xy[0], p[1] - xy[1]))
            if d <= max_dist and (best is None or d < best[0]):
                best = (d, h, p, a.split("_")[1])
        return None if best is None else (best[1], best[2], best[3])

    def conveyor_speed(self, v):
        self.sim.setFloatSignal(self.cfg["conveyor_signal"], float(v))

    def spawn_interval(self, s):
        self.sim.setFloatSignal(self.cfg["spawn_signal"], float(s))

    def counters(self):
        g = lambda n: self.sim.getInt32Signal(n) or 0
        return {"spawned": g("spawnedCount"), "missed": g("missedCount")}

    def proximity_detect(self):
        return bool(self.sim.readProximitySensor(self.handle(self.cfg["proximity_sensor"]))[0])

    def read_camera_rgb(self):
        buf, (w, h) = self.sim.getVisionSensorImg(self.handle(self.cfg["vision_sensor"]))
        return np.frombuffer(buf, dtype=np.uint8).reshape(h, w, 3)[::-1]
