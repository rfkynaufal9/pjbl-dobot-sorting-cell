"""Diagnostik 4: apakah q3 bebas bila tabrakan INTERNAL lengan dimatikan?
Kondisi uji (tiap kondisi: simulasi start-stop, perubahan hilang saat stop):
  0 tanpa perubahan | 1 empat link di daftar kontak non-respondable | 2 semua shape /Dobot kecuali suctionCup non-respondable
Untuk tiap kondisi: q1=-0.9,q2=0.33, q3 diperintah 0.9 -> 0.5 -> 0.3 -> 0.1 -> -0.1 (3 s), cetak q3 aktual & tip z.
  python scripts/14_diag_self_collision.py     (kirim SELURUH output)
"""
import sys, os
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from config import CFG
from robot import Robot

r = Robot(CFG); sim = r.sim
r.spawn_interval(0.0)
LINKS = ["/Dobot/auxMotor1/auxLink", "/Dobot/auxMotor2/link", "/Dobot/auxJoint/auxLink", "/Dobot/motor2/link"]


def dobot_shapes(exclude_alias="suctionCup"):
    root = r.handle("/Dobot")
    out = []
    for h in sim.getObjectsInTree(root, sim.object_shape_type, 0):
        path = sim.getObjectAlias(h, 1)
        if exclude_alias in path:
            continue
        out.append((h, path))
    return out


def apply(cond):
    if cond == 1:
        hs = []
        for p in LINKS:
            try: hs.append((r.handle(p), p))
            except Exception as e: print("  tidak ada:", p)
    elif cond == 2:
        hs = dobot_shapes()
    else:
        return 0
    for h, _ in hs:
        sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)
    return len(hs)


for cond, name in [(0, "tanpa perubahan"), (1, "4 link kontak non-respondable"), (2, "semua shape Dobot (kecuali suction) non-respondable")]:
    r.start(); r.wait(0.3)
    n = apply(cond)
    print(f"\n=== kondisi {cond}: {name} ({n} shape diubah) ===")
    for q3 in (0.9, 0.5, 0.3, 0.1, -0.1):
        r.set_joints([-0.9, 0.0, 0.9, 0.0]); r.wait(2.0)
        r.set_joints([-0.9, 0.33, q3, 0.0]); r.wait(3.0)
        q = r.joint_positions()
        print(f" cmd q3={q3:5.2f} -> q3_sim={q[2]:6.3f} (selisih {q[2]-q3:+.3f}) tip_z={r.tip_position()[2]*1000:6.1f}mm")
    r.set_joints([0, 0, 0, 0]); r.wait(1.0); r.stop()
    import time; time.sleep(1.0)
print("\nTafsir: kondisi 1 atau 2 membuat selisih ~0 -> tabrakan internal penyebabnya; saya buat perbaikannya di Robot.")
