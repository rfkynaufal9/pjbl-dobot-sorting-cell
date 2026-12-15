"""Tahap 2b: uji FK/IK sesuai penugasan.
  A. fk(ik(p)) = p            (offline, ribuan titik acak dalam batas sendi scene)
  B. galat FK vs simulator    (live, pose acak BARU, q4 acak) -> target <= 1 mm
  C. galat ujung-ke-ujung IK  (live: target p -> ik -> gerak -> posisi TCP simulator)
Keluaran: data/fk_validation.csv, data/fk_validation.png, data/fk_ik_summary.json
Opsi --offline: hanya bagian A (tidak butuh CoppeliaSim).
"""
import sys, os, csv, json, argparse
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from kinematics import DobotKinematics

ap = argparse.ArgumentParser()
ap.add_argument("--offline", action="store_true")
ap.add_argument("--n", type=int, default=60)
ap.add_argument("--seed", type=int, default=123)
ap.add_argument("--zmin", type=float, default=0.055, help="lewati pose yang diprediksi FK berujung di bawah z ini (kontak lantai/konveyor)")
args = ap.parse_args()

here = os.path.dirname(os.path.abspath(__file__))
data = os.path.join(here, "..", "data")
kin = DobotKinematics.load(os.path.join(data, "dobot_params.json"))
lim = kin.limits
summary = {}

# ---------- A. fk(ik(p)) = p ----------
rng = np.random.default_rng(args.seed)
errsA, n_try = [], 0
for _ in range(5000):
    q = lim[:, 0] + rng.uniform(0, 1, 4) * (lim[:, 1] - lim[:, 0])
    p = kin.fk(q)
    if np.hypot(p[0] - kin.p["bx"], p[1] - kin.p["by"]) < 0.03:
        continue
    n_try += 1
    try:
        qi = kin.ik(p, q4=q[3], q_ref=q)
    except ValueError:
        continue
    errsA.append(np.linalg.norm(kin.fk(qi) - p))
errsA = np.array(errsA)
summary["A_roundtrip"] = {"n": int(len(errsA)), "n_tried": n_try, "max_m": float(errsA.max()),
                          "pass": bool(errsA.max() < 1e-6)}
print(f"A. fk(ik(p))=p : {len(errsA)}/{n_try} titik terselesaikan, galat max = {errsA.max():.2e} m "
      f"-> {'LULUS' if summary['A_roundtrip']['pass'] else 'GAGAL'}")

if not args.offline:
    from config import CFG
    from robot import Robot
    r = Robot(CFG); r.start(); r.wait(0.5)
    lim_sim = r.joint_limits()
    if not np.allclose(lim_sim, lim, atol=1e-6):
        print("PERINGATAN: batas sendi scene berbeda dari dobot_params.json; jalankan ulang 04_calibrate_fk.py")

    # ---------- B. FK vs simulator ----------
    rngB = np.random.default_rng(args.seed + 1)
    span = lim_sim[:, 1] - lim_sim[:, 0]
    lo = lim_sim[:, 0] + span * np.array([0.20, 0.05, 0.00, 0.1])      # sama dgn skrip 04; q4 ikut acak
    hi = lim_sim[:, 0] + span * np.array([0.80, 0.50, 0.65, 0.9])
    def safe_pose(rg):
        for _ in range(1000):
            q = rg.uniform(lo, hi)
            if kin.fk(q)[2] >= args.zmin:
                return q
        raise SystemExit("Tidak menemukan pose bebas kontak; turunkan --zmin")
    rows, eB = [], []
    for i in range(args.n):
        qc = safe_pose(rngB)
        qa, tip, ok = r.move_and_settle(qc)
        pf = kin.fk(qa)
        e = np.linalg.norm(pf - tip) * 1000
        eB.append(e)
        rows.append([i, *np.round(qa, 6), *np.round(tip, 6), *np.round(pf, 6), round(e, 4), int(ok)])
    eB = np.array(eB)
    summary["B_fk_vs_sim"] = {"n": int(len(eB)), "mean_mm": float(eB.mean()), "max_mm": float(eB.max()),
                              "pass_le_1mm": bool(eB.max() <= 1.0)}
    print(f"B. FK vs simulator: n={len(eB)} mean={eB.mean():.4f} mm  max={eB.max():.4f} mm "
          f"-> {'LULUS' if eB.max() <= 1.0 else 'GAGAL (> 1 mm)'}")

    # ---------- C. IK ujung-ke-ujung ----------
    rngC = np.random.default_rng(args.seed + 2)
    eC, rowsC = [], []
    for i in range(args.n // 2):
        qs = safe_pose(rngC)
        target = kin.fk(qs)                                    # titik yang pasti terjangkau
        try:
            qi = kin.ik(target, q_ref=qs)
        except ValueError:
            continue
        qa, tip, ok = r.move_and_settle(qi)
        e = np.linalg.norm(tip - target) * 1000
        eC.append(e); rowsC.append([i, *np.round(target, 5), *np.round(tip, 5), round(e, 4)])
    eC = np.array(eC)
    summary["C_ik_end_to_end"] = {"n": int(len(eC)), "mean_mm": float(eC.mean()), "max_mm": float(eC.max())}
    print(f"C. IK ujung-ke-ujung: n={len(eC)} mean={eC.mean():.4f} mm  max={eC.max():.4f} mm")
    r.move_and_settle([0, 0, 0, 0]); r.stop()

    with open(os.path.join(data, "fk_validation.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["i", "q1", "q2", "q3", "q4", "sim_x", "sim_y", "sim_z", "fk_x", "fk_y", "fk_z", "err_mm", "settled"])
        w.writerows(rows)

    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    ax[0].hist(eB, bins=20); ax[0].axvline(1.0, color="r", ls="--", label="batas 1 mm")
    ax[0].set(title="Galat FK vs simulator", xlabel="mm", ylabel="jumlah"); ax[0].legend()
    ax[1].hist(eC, bins=20, color="C1"); ax[1].set(title="Galat IK ujung-ke-ujung", xlabel="mm")
    fig.tight_layout(); fig.savefig(os.path.join(data, "fk_validation.png"), dpi=150)

with open(os.path.join(data, "fk_ik_summary.json"), "w") as f:
    json.dump(summary, f, indent=2)
print("ringkasan -> data/fk_ik_summary.json  (salin angka ke logbook)")
