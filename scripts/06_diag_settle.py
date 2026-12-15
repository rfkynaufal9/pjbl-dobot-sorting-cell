"""Diagnostik: kenapa lengan 'belum diam'? Perintahkan satu pose, cetak q dan TCP tiap 0.1 s simulasi.
Kirim output (dan data/diag_settle.csv) kalau kalibrasi masih gagal."""
import sys, os, csv, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from config import CFG
from robot import Robot
r = Robot(CFG); r.start(); r.wait(0.5)
lim = r.joint_limits(); qc = lim.mean(1) * 0 + np.array([0.4, 0.5 * lim[1, 1], 0.5 * lim[2, 1], 0.0])
print("q perintah =", np.round(qc, 3), " dt =", r.dt())
r.set_joints(qc)
rows, t0, prev = [], r.sim_time(), None
while r.sim_time() - t0 < 6.0:
    r.step(max(1, int(round(0.1 / r.dt()))))
    q, tip = r.joint_positions(), r.tip_position()
    d = 0 if prev is None else np.abs(q - prev).max()
    prev = q
    rows.append([round(r.sim_time() - t0, 2), *np.round(q, 5), *np.round(tip, 5), d])
    print(f"t={rows[-1][0]:4.1f}  q={np.round(q,4)}  tip={np.round(tip,4)}  dq/0.1s={d:.2e}")
r.set_joints([0, 0, 0, 0]); r.wait(1.0); r.stop()
with open(os.path.join(os.path.dirname(__file__), "..", "data", "diag_settle.csv"), "w", newline="") as f:
    w = csv.writer(f); w.writerow(["t", "q1", "q2", "q3", "q4", "tx", "ty", "tz", "dq"]); w.writerows(rows)
