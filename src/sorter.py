"""Sel sortir (Soal 3, butir 4): konveyor berhenti saat balok tiba di stasiun ambil -> robot ambil ->
letakkan ke wadah sesuai warna -> konveyor jalan lagi.

State machine:
  INIT -> WATCH -> DESCEND -> GRASP -> LIFT -> TRANSPORT -> PLACE -> RELEASE -> RETURN -> WATCH ...
                                 ^________ (suction signal gagal: ganti mode attach) ___|
  Kegagalan di state mana pun -> _fail(): catat ke CSV, suction OFF, kembali ke pose siap, konveyor jalan.
  WATCH menghabiskan waktu sesi -> FINISH (konveyor stop, kembali HOME, ringkasan).

Hanya memanggil method kelas Robot (tidak menyentuh simulator langsung).
Semua posisi/tinggi dibaca dari scene lewat Robot; hanya q -> posisi lewat FK/IK buatan sendiri.
"""
import collections
from enum import Enum, auto
import numpy as np
import trajectory as tj


class S(Enum):
    INIT = auto(); WATCH = auto(); DESCEND = auto(); GRASP = auto(); LIFT = auto()
    TRANSPORT = auto(); PLACE = auto(); RELEASE = auto(); RETURN = auto(); FINISH = auto()


class SortingCell:
    def __init__(self, robot, kin, clf, logger, cfg, belt_speed, session="sort"):
        self.r, self.kin, self.clf, self.log, self.cfg = robot, kin, clf, logger, cfg
        if cfg.get("q3_min_rad") is not None and kin.limits is not None:   # batas fisik sendi 3 > batas scene
            kin.limits = kin.limits.copy()
            kin.limits[2, 0] = max(kin.limits[2, 0], cfg["q3_min_rad"])
        self.v, self.session = float(belt_speed), session
        self.dt = max(robot.dt(), 0.02)
        self.queue = collections.deque()          # label warna per balok (urut kedatangan di kamera)
        self._votes, self._in_view, self._prox_prev = [], False, False
        self.trial, self.rows = 0, []
        self.job, self._fell_back = None, False
        self._read_scene()
        self._check_reach()

    # ------------------------------------------------------------------ scene
    def _read_scene(self):
        r, c = self.r, self.cfg
        self.block = c["block_size"]
        self.belt_y = r.position_of(c["conveyor"])[1]
        belt_top = r.object_top_z(c["conveyor"])
        self.pick_x = r.position_of(c["proximity_sensor"])[0] + c["pick_dx"]
        self.z_grasp = belt_top + self.block + c["grasp_clearance"]
        self.z_appr = self.z_grasp + c["approach_h"]
        self.bins = {}
        for col, path in c["bins"].items():
            top = r.object_top_z(path)
            self.bins[col] = {"xy": r.position_of(path)[:2],
                              "radius": float(r.object_extent(path)[:2].max() / 2),
                              "z_release": top + self.block + c["release_clearance"]}
        # tinggi transit: sekecil-kecilnya jangkauan lengan di stasiun ambil & semua wadah (batas q3 membatasi z maksimum)
        want = max([self.z_appr] + [b["z_release"] + c["approach_h"] for b in self.bins.values()])
        cols = [np.array([self.pick_x, self.belt_y])] + [b["xy"] for b in self.bins.values()]
        zmax = min(self._max_reach_z(xy, want) for xy in cols)
        self.z_travel = min(want, zmax)
        self.lift_h = self.z_travel - self.z_grasp
        if self.lift_h < c["min_lift"]:
            raise SystemExit(f"Angkat hanya {self.lift_h*1000:.1f} mm (< {c['min_lift']*1000:.0f} mm): titik ambil/wadah terlalu jauh "
                             f"untuk batas q3. Dekatkan konveyor/wadah ke lengan di scene.")
        print(f"[sorter] tinggi transit {self.z_travel*1000:.1f} mm (diinginkan {want*1000:.0f}); angkat {self.lift_h*1000:.1f} mm")
        self.p_pick_up = np.array([self.pick_x, self.belt_y, self.z_travel])
        self.p_pick = np.array([self.pick_x, self.belt_y, self.z_grasp])
        lim = r.joint_limits()
        self.q_home = np.clip(np.zeros(4), lim[:, 0], lim[:, 1])

    def _max_reach_z(self, xy, z_hi, margin=0.003):
        """z tertinggi (<= z_hi) yang masih terjangkau di atas xy (dengan batas sendi efektif), dikurangi margin."""
        for z in np.arange(z_hi, 0.0, -0.001):
            if self.kin.reachable(np.array([xy[0], xy[1], z])):
                return z - margin
        return 0.0

    def _check_reach(self):
        pts = {"pick_atas": self.p_pick_up, "pick": self.p_pick}
        for col, b in self.bins.items():
            pts[f"{col}_atas"] = np.array([*b["xy"], self.z_travel])
            pts[f"{col}_letak"] = np.array([*b["xy"], b["z_release"]])
        bad = [n for n, p in pts.items() if not self.kin.reachable(p)]
        if bad:
            raise SystemExit(f"Titik di luar jangkauan/batas sendi: {bad}\n"
                             f"Geser objek di scene atau turunkan approach_h. Titik: "
                             f"{ {n: np.round(p, 3).tolist() for n, p in pts.items()} }")
        self.q_ready = self.kin.ik(self.p_pick_up, q_ref=self.q_home)
        # jalur MoveJ membawa balok dari pick ke tiap wadah: celah balok vs sabuk harus > 0 sepanjang jalur
        belt_top = self.z_grasp - self.block - self.cfg["grasp_clearance"]
        for col, b in self.bins.items():
            qb = self.kin.ik(np.array([*b["xy"], self.z_travel]), q_ref=self.q_ready)
            _, Q = tj.movej(self.q_ready, qb, self.cfg["joint_speed"], 0.05)
            zmin = float(self.kin.fk(Q)[:, 2].min()) - self.block
            if zmin - belt_top < 0.002:
                print(f"[sorter] PERINGATAN jalur ke wadah {col}: dasar balok turun ke {1000*(zmin-belt_top):.1f} mm "
                      f"di atas sabuk (menyeret?). Dekatkan wadah/sabuk.")

    # ------------------------------------------------------------------ gerak
    def _run(self, t_q):
        t, Q = t_q
        self.r.execute_joint_traj(t, Q)
        self.q_cmd = Q[-1]

    def _movej(self, q1):
        self._run(tj.movej(self.q_cmd, q1, self.cfg["joint_speed"], self.dt, self.cfg["min_seg_time"]))

    def _movel(self, p1):
        p0 = self.kin.fk(self.q_cmd)
        self._run(tj.movel(self.kin, p0, p1, self.q_cmd, self.cfg["lin_speed"], self.dt,
                           self.cfg["min_seg_time"]))

    def _go_ready(self):
        """Pemulihan aman: naik dulu bila rendah, lalu MoveJ ke pose siap di atas stasiun ambil."""
        p = self.kin.fk(self.q_cmd)
        if p[2] < self.z_travel - 1e-3:
            self._movel(np.array([p[0], p[1], self.z_travel]))
        self._movej(self.q_ready)

    # ------------------------------------------------------------------ kamera (klasifikasi warna)
    def _camera_tick(self):
        label, cov = self.clf.classify(self.r.read_camera_rgb())
        if label is not None:
            self._votes.append(label); self._in_view = True
        elif self._in_view:                        # balok baru saja meninggalkan bidang pandang
            self.queue.append(collections.Counter(self._votes).most_common(1)[0][0])
            self._votes, self._in_view = [], False

    # ------------------------------------------------------------------ state handlers
    def s_init(self):
        r = self.r
        r.suction(False)
        r.set_joints(self.q_home); r.wait(1.0)
        self.q_cmd = np.array(r.joint_positions())
        self._movej(self.q_ready)
        self.t_end = r.sim_time() + self.duration
        r.spawn_interval(self.spawn_s)
        r.conveyor_speed(self.v)
        return S.WATCH

    def s_watch(self):
        r = self.r
        while True:
            if r.sim_time() >= self.t_end:
                return S.FINISH
            r.step()
            self._camera_tick()
            det = r.proximity_detect()
            rising, self._prox_prev = det and not self._prox_prev, det
            if rising:
                break
        t0 = r.sim_time()
        # sensor mendeteksi sisi depan balok; jalan terus setengah sisi agar pusat balok tepat di titik ambil
        r.wait(self.block / 2 / self.v + self.cfg["stop_trim_s"])
        r.conveyor_speed(0.0)
        r.wait(self.cfg["stop_settle"])
        self.trial += 1
        cube = r.nearest_cube((self.pick_x, self.belt_y), 0.05)
        self.job = {"t0": t0, "trial": self.trial,
                    "pred": self.queue.popleft() if self.queue else None,
                    "cube": None if cube is None else cube[0],
                    "true": None if cube is None else cube[2],
                    "pos_err": "", "z0": None if cube is None else cube[1][2]}
        if self.job["cube"] is None:
            return self._fail("no_cube_at_station")
        if self.job["pred"] is None:
            return self._fail("no_color_label")
        return S.DESCEND

    def s_descend(self):
        self._movel(self.p_pick)
        return S.GRASP

    def s_grasp(self):
        r, j = self.r, self.job
        r.settle(t_min=self.cfg["settle_grasp"], timeout=3.0)
        tip, cp = r.tip_position(), r.object_position(j["cube"])
        j["pos_err"] = round(float(np.hypot(*(tip[:2] - cp[:2]))) * 1000, 2)
        j["dx"], j["dy"] = (round(float(v) * 1000, 2) for v in (tip[:2] - cp[:2]))   # tanda: + = ujung di +X/+Y dari pusat balok
        j["dbg"] = f"tipz_cmd={self.z_grasp * 1000:.1f}mm tipz_sim={tip[2] * 1000:.1f}mm cubez={cp[2] * 1000:.1f}mm"
        r.suction(True)
        j["dbg"] += f" mode={r.suction_mode} {r.attach_dbg} attached={r._attached is not None}"
        r.wait(self.cfg["dwell_grasp"])
        return S.LIFT

    def s_lift(self):
        r, j = self.r, self.job
        self._movel(self.p_pick_up)
        r.settle(t_min=self.cfg["settle_lift"], timeout=4.0)     # lengan jajaran genjang tertinggal dari perintah
        if r.object_position(j["cube"])[2] - j["z0"] > 0.5 * self.lift_h:
            return S.TRANSPORT
        r.suction(False)
        if self.cfg["suction_mode"] == "auto" and not self._fell_back:
            self._fell_back = True
            r.set_suction_mode("attach")
            print("[sorter] suction signal tidak mengangkat balok -> pakai mode attach (virtual)")
            j["note"] = "fallback_attach"
            return S.DESCEND
        cz = r.object_position(j["cube"])[2]
        tip = r.tip_position()
        qa = np.round(r.joint_positions(), 3).tolist()
        qc = np.round(self.q_cmd, 3).tolist()
        lim = np.round(r.joint_limits(), 3).tolist()
        return self._fail(f"suction_no_lift [{j.get('dbg')} cubez_after={cz * 1000:.1f}mm "
                          f"tip_after={np.round(tip * 1000, 1).tolist()}mm target_z={self.z_travel * 1000:.0f}mm "
                          f"q_cmd={qc} q_sim={qa} limits={lim}]")

    def s_transport(self):
        b = self.bins[self.job["pred"]]
        self._movej(self.kin.ik(np.array([*b["xy"], self.z_travel]), q_ref=self.q_cmd))
        return S.PLACE

    def s_place(self):
        b = self.bins[self.job["pred"]]
        self._movel(np.array([*b["xy"], b["z_release"]]))
        return S.RELEASE

    def s_release(self):
        r = self.r
        r.settle(t_min=self.cfg["settle_grasp"], timeout=3.0)
        r.suction(False)
        r.wait(self.cfg["dwell_release"])
        return S.RETURN

    def s_return(self):
        r, j = self.r, self.job
        self._go_ready()
        r.wait(self.cfg["settle_place"])
        cp = r.object_position(j["cube"])
        landed = None
        for col, b in self.bins.items():
            if np.hypot(*(cp[:2] - b["xy"])) <= b["radius"] and cp[2] < b["z_release"]:
                landed = col
        self._finish_trial(picked=True, landed=landed,
                           ok=bool(landed == j["true"]),
                           reason="" if landed == j["true"] else
                           ("wrong_bin" if landed else "not_in_any_bin"))
        return S.WATCH

    def s_finish(self):
        r = self.r
        r.conveyor_speed(0.0); r.spawn_interval(0.0)
        self._go_ready(); self._movej(self.q_home)
        return None

    # ------------------------------------------------------------------ pencatatan
    def _finish_trial(self, picked, landed, ok, reason):
        r, j = self.r, self.job
        r.conveyor_speed(self.v)                       # konveyor jalan lagi
        self._prox_prev = r.proximity_detect()
        row = dict(session=self.session, trial=j["trial"], belt_speed=self.v, true_color=j["true"],
                   pred_color=j["pred"], bin_color=landed, picked=int(picked), placed_ok=int(ok),
                   missed=0, pos_err_mm=j["pos_err"], pos_dx_mm=j.get("dx", ""), pos_dy_mm=j.get("dy", ""), cycle_time_s=round(r.sim_time() - j["t0"], 2),
                   failure_reason=reason or j.get("note", ""))
        self.log.log(**row)
        self.rows.append(row)
        print(f"#{row['trial']:3d} true={row['true_color']} pred={row['pred_color']} bin={landed} "
              f"ok={row['placed_ok']} err={row['pos_err_mm']} mm cycle={row['cycle_time_s']} s {reason}")
        self.job = None

    def _fail(self, reason):
        r, j = self.r, self.job
        r.suction(False)
        try:
            self._go_ready()
        except Exception:
            pass
        self._finish_trial(picked=False, landed=None, ok=False, reason=reason)
        return S.WATCH

    # ------------------------------------------------------------------ jalankan
    def run(self, duration_s=300.0, spawn_s=8.0):
        self.duration, self.spawn_s = float(duration_s), float(spawn_s)
        handlers = {S.INIT: self.s_init, S.WATCH: self.s_watch, S.DESCEND: self.s_descend,
                    S.GRASP: self.s_grasp, S.LIFT: self.s_lift, S.TRANSPORT: self.s_transport,
                    S.PLACE: self.s_place, S.RELEASE: self.s_release, S.RETURN: self.s_return,
                    S.FINISH: self.s_finish}
        state, t_start = S.INIT, None
        while state is not None:
            if state is S.WATCH and t_start is None:
                t_start = self.r.sim_time()
            try:
                state = handlers[state]()
            except (ValueError, RuntimeError) as e:    # IK di luar jangkauan, dsb. -> catat, lanjut
                if self.job is None:
                    raise
                state = self._fail(f"exception: {e}")
        return self.summary(self.r.sim_time() - t_start)

    def summary(self, elapsed):
        c = self.r.counters()
        n = len(self.rows)
        picked = [x for x in self.rows if x["picked"]]
        correct = [x for x in self.rows if x["placed_ok"]]
        cls_ok = [x for x in self.rows if x["true_color"] and x["true_color"] == x["pred_color"]]
        s = {"belt_speed": self.v, "elapsed_s": round(elapsed, 1), "spawned": c["spawned"],
             "missed": c["missed"], "trials": n, "picked": len(picked), "sorted_correct": len(correct),
             "missed_pct": round(100 * c["missed"] / max(c["spawned"], 1), 1),
             "classification_acc_pct": round(100 * len(cls_ok) / max(n, 1), 1),
             "sort_acc_pct": round(100 * len(correct) / max(n, 1), 1),
             "throughput_per_min": round(len(correct) / (elapsed / 60.0), 2),
             "mean_cycle_s": round(float(np.mean([x["cycle_time_s"] for x in picked])), 2) if picked else None}
        self.log.log(session=self.session, trial="SUMMARY", belt_speed=self.v, missed=c["missed"],
                     failure_reason=str(s))
        return s
