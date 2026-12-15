"""Tahap 2a: kumpulkan sampel (q aktual -> posisi TCP simulator) lalu estimasi parameter FK.
Prasyarat: scene sudah dibangun (00) dan simulasi STOP. Skrip ini menyalakan simulasi sendiri.
Keluaran: data/calib_samples.csv, data/dobot_params.json (parameter + batas sendi dari scene).

Pose acak diambil di 60% tengah rentang sendi (hindari tabrakan dengan konveyor/wadah/lantai);
q4 dibuat 0. Pose yang menabrak objek menjadi outlier dan dibuang otomatis oleh kalibrasi.
"""
import sys, os, csv, argparse
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from config import CFG
from robot import Robot
from calibration import fit_params
from kinematics import DobotKinematics

ap = argparse.ArgumentParser()
ap.add_argument("--n", type=int, default=60, help="jumlah sampel BERSIH yang dicari")
ap.add_argument("--max_tries", type=int, default=300)
ap.add_argument("--zmin", type=float, default=0.055,
                help="sampel dengan z ujung < zmin dibuang (ujung menyentuh lantai/konveyor, bukan kinematika murni)")
ap.add_argument("--seed", type=int, default=0)
args = ap.parse_args()

here = os.path.dirname(os.path.abspath(__file__))
data = os.path.join(here, "..", "data"); os.makedirs(data, exist_ok=True)

r = Robot(CFG); r.start(); r.wait(0.5)
lim = r.joint_limits()                              # DARI SCENE
print("batas sendi (rad):\n", np.round(lim, 4))
rng = np.random.default_rng(args.seed)
# Rentang pengambilan: q1 60% tengah; q2 di 5-50% rentang dan q3 di 0-65% rentang (lengan relatif tinggi
# agar ujung tidak menyentuh lantai/konveyor). Ini hanya heuristik pengambilan sampel, BUKAN dimensi robot.
span = lim[:, 1] - lim[:, 0]
lo = lim[:, 0] + span * np.array([0.20, 0.05, 0.00, 0.5])
hi = lim[:, 0] + span * np.array([0.80, 0.50, 0.65, 0.5])

rows, Q, P, n_bad = [], [], [], 0
for k in range(args.max_tries):
    if len(Q) >= args.n:
        break
    qc = rng.uniform(lo, hi); qc[3] = 0.0
    qa, tip, ok = r.move_and_settle(qc)
    clean = bool(ok and tip[2] >= args.zmin)
    n_bad += (not clean)
    rows.append([k, *np.round(qc, 5), *np.round(qa, 6), *np.round(tip, 6), int(ok), int(clean)])
    if clean:
        Q.append(qa); P.append(tip)
    if (k + 1) % 10 == 0:
        print(f"  percobaan {k+1}: bersih {len(Q)}/{args.n}, dibuang {n_bad} (diam/kontak)")
r.move_and_settle([0, 0, 0, 0]); r.stop()

with open(os.path.join(data, "calib_samples.csv"), "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["i", "q1c", "q2c", "q3c", "q4c", "q1", "q2", "q3", "q4", "tx", "ty", "tz", "settled", "clean"])
    w.writerows(rows)
print(f"tersimpan data/calib_samples.csv  ({len(Q)} bersih dari {len(rows)} percobaan)")
if len(Q) < 12:
    raise SystemExit("Sampel bersih < 12. Turunkan --zmin sedikit (mis. 0.05) atau kirim data/calib_samples.csv ke asisten.")

kin, info = fit_params(np.array(Q), np.array(P))
kin.limits = lim
out = os.path.join(data, "dobot_params.json")
kin.save(out, extra={"calib_rms_mm": info["rms_mm"], "calib_max_mm": info["max_mm"],
                     "calib_n": info["n"], "calib_n_inlier": info["n_inlier"]})
print("tersimpan", out)
bad = np.where(info["err_mm"] > 5.0)[0]
if len(bad):
    print("outlier (kemungkinan tabrakan/belum diam), indeks sampel:", bad.tolist())
if info["rms_mm"] > 0.5:
    print("PERINGATAN: RMS > 0.5 mm. Cek data/calib_samples.csv; mungkin tip tidak tepat di sumbu q4 "
          "atau model kinematika perlu ditinjau (kirim hasil ini ke asisten).")
print(f"yaw model: o1 = {kin.p['o1']:.4f} rad ({np.degrees(kin.p['o1']):.1f} deg); q1=0 menghadap azimut itu dari +X.")
print("Berikutnya: python scripts/05_test_fk_ik.py")
