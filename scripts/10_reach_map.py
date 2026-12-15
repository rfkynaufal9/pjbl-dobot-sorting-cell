"""Peta jangkauan: pada jarak r dari sumbu q1, berapa rentang tinggi ujung (z) yang bisa dicapai dgn batas sendi EFEKTIF
(q3 >= q3_min_rad)? Tanpa simulator. Dipakai untuk menentukan letak konveyor/wadah di scene.
  python scripts/10_reach_map.py
Kirim seluruh output ke asisten."""
import sys, os
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from config import CFG
from kinematics import DobotKinematics

here = os.path.dirname(os.path.abspath(__file__))
kin = DobotKinematics.load(os.path.join(here, "..", "data", "dobot_params.json"))
kin.limits = kin.limits.copy()
if CFG.get("q3_min_rad") is not None:
    kin.limits[2, 0] = max(kin.limits[2, 0], CFG["q3_min_rad"])
p = kin.p
print("parameter:", {k: round(v, 4) for k, v in p.items()})
print("batas sendi efektif (rad):", np.round(kin.limits, 3).tolist())

belt_top = 0.04                              # dari 00_build_scene.py
z_grasp = belt_top + CFG["block_size"]
z_rel = 0.02 + CFG["block_size"] + CFG["release_clearance"]
print(f"\nz ambil (ujung) = {z_grasp*1000:.0f} mm, z letak di wadah = {z_rel*1000:.0f} mm")
print("\n r[mm]  z_min[mm]  z_max[mm]  angkat_dari_ambil[mm]  ket")
th = p["o1"]                                 # arah q1 = 0
good = []
for r in np.arange(0.10, 0.341, 0.01):
    zs = [z for z in np.arange(0.0, 0.30, 0.001)
          if kin.reachable(np.array([p["bx"] + (r + 0.0) * np.cos(th), p["by"] + r * np.sin(th), z]))]
    if not zs:
        print(f" {r*1000:5.0f}      -          -          -"); continue
    zmin, zmax = min(zs), max(zs) - 0.003
    lift = zmax - z_grasp
    ok_pick = zmin <= z_grasp and lift >= 0.020
    ok_bin = zmin <= z_rel and zmax >= z_rel + 0.010
    tag = ("AMBIL-OK " if ok_pick else "") + ("WADAH-OK" if ok_bin else "")
    if ok_pick or ok_bin: good.append((r, ok_pick, ok_bin))
    print(f" {r*1000:5.0f}  {zmin*1000:8.1f}  {zmax*1000:9.1f}  {lift*1000:14.1f}      {tag}")

pk = [r for r, a, b in good if a]
bn = [r for r, a, b in good if b]
print("\nRingkasan:")
print("  jarak cocok untuk titik AMBIL (angkat >= 20 mm):", (f"{min(pk)*1000:.0f}-{max(pk)*1000:.0f} mm" if pk else "TIDAK ADA"))
print("  jarak cocok untuk WADAH:", (f"{min(bn)*1000:.0f}-{max(bn)*1000:.0f} mm" if bn else "TIDAK ADA"))
print("  saat ini di scene: titik ambil r = %.0f mm, wadah r = 220 mm" % (np.hypot(0.15, 0.19) * 1000))
