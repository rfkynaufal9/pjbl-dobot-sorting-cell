"""Diagnostik 3: KENAPA sendi 3 (motor3) macet di q3 ~ 0.5 rad padahal scene mengizinkan -0.175?
Membedakan dua kemungkinan penyebab:
  (A) batas TORSI: gaya sendi saat macet ~ gaya maksimum  -> naikkan gaya maks / gain PID (perbaikan di Robot).
  (B) HALANGAN / batas keras: gaya sendi jauh < gaya maks -> ada tabrakan/penahan mekanis (lihat daftar kontak).
Urutan: q1=-0.9, q2=0.33 tetap; q3 diperintah turun 0.9 -> 0.5 -> 0.3 -> 0.1 -> -0.1 (tiap 3 s).
Lalu ulangi dengan gaya maks sendi x1, x5, x20. Tanpa balok, tanpa sabuk. Jalankan dgn simulasi STOP:
  python scripts/11_diag_q3_force.py        (kirim SELURUH output ke asisten)
"""
import sys, os
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from config import CFG
from robot import Robot

r = Robot(CFG); sim = r.sim
r.spawn_interval(0.0)
m3 = r.joints[2]


def safe(f, default="?"):
    try: return f()
    except Exception as e: return default


def contacts():
    """Pasangan objek yang bersentuhan (best effort; API getContactInfo berbeda antar versi)."""
    out, i = [], 0
    while i < 60:
        try:
            info = sim.getContactInfo(sim.handle_all, sim.handle_all, i)
        except Exception:
            break
        if not info: break
        try:
            a, b = info[0]
            out.append((sim.getObjectAlias(a, 1), sim.getObjectAlias(b, 1)))
        except Exception:
            out.append(str(info)[:80])
        i += 1
    return out


f0 = safe(lambda: sim.getJointTargetForce(m3))
print("gaya maks motor3 awal:", f0, " | PID/ctrl mode:",
      safe(lambda: sim.getObjectInt32Param(m3, sim.jointintparam_dynctrlmode)))
print("script bawaan membatasi? cek manual: data/dobot_script_full.txt (hasil 09_diag_q3.py)\n")
r.start(); r.wait(0.5)

for scale in (1, 5, 20):
    if isinstance(f0, (int, float)):
        for j in r.joints:
            fj = safe(lambda: sim.getJointTargetForce(j))
            if isinstance(fj, (int, float)): sim.setJointTargetForce(j, fj * scale / (1 if scale == 1 else 1))
    print(f"=== gaya maks sendi x{scale} (motor3 = {safe(lambda: sim.getJointTargetForce(m3))}) ===")
    for q3 in (0.9, 0.5, 0.3, 0.1, -0.1):
        r.set_joints([-0.9, 0.0, 0.9, 0.0]); r.wait(2.0)
        r.set_joints([-0.9, 0.33, q3, 0.0])
        r.wait(3.0)
        q = r.joint_positions()
        F = safe(lambda: sim.getJointForce(m3))
        tag = ""
        if isinstance(F, (int, float)) and isinstance(f0, (int, float)):
            tag = "  <- TORSI JENUH (A)" if abs(F) > 0.9 * abs(f0 * scale) else ""
        print(f" cmd q3={q3:5.2f} -> q3_sim={q[2]:6.3f} (selisih {q[2]-q3:+.3f}) gaya={F} tip_z={r.tip_position()[2]*1000:6.1f}mm{tag}")
        if abs(q[2] - q3) > 0.05:
            print("   kontak:", contacts()[:8])
r.set_joints([0, 0, 0, 0]); r.wait(1.0); r.stop()
print("\nTafsir: jika q3_sim ikut perintah saat gaya x5/x20 -> penyebab (A), gaya maks diperbesar di Robot.__init__.\n"
      "Jika tetap macet di nilai yang sama dan gaya << maks -> (B) penahan mekanis: kirim daftar kontak.")
