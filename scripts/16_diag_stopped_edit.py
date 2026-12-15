"""Diagnostik 6: ulang uji tabrakan internal dengan perubahan diterapkan SAAT SIMULASI STOP (baru berlaku di fisika).
Bertahap (kumulatif):
  A  4 link kontak non-respondable
  B  A + semua shape /Dobot (kecuali suctionCup) non-respondable
  C  B + maxVel sendi 1-4 dinaikkan ke 3.0 rad/s (bawaan motor2/3 = 0.384)
Tiap tahap: q1=-0.9,q2=0.33, q3 diperintah 0.9 -> 0.5 -> 0.3 -> 0.1 -> -0.1 (3 s). Di akhir semua dikembalikan.
Simulasi STOP.   python scripts/16_diag_stopped_edit.py     (kirim SELURUH output)
"""
import sys, os, time
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from config import CFG
from robot import Robot

r = Robot(CFG); sim = r.sim
r.spawn_interval(0.0)
if sim.getSimulationState() != sim.simulation_stopped:
    sim.stopSimulation(); time.sleep(1.5)
LINKS = ["/Dobot/auxMotor1/auxLink", "/Dobot/auxMotor2/link", "/Dobot/auxJoint/auxLink", "/Dobot/motor2/link"]
orig_resp, orig_vel = {}, {}


def set_resp(h):
    if h not in orig_resp:
        orig_resp[h] = sim.getObjectInt32Param(h, sim.shapeintparam_respondable)
    sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 0)


def stage_A():
    for p in LINKS:
        try: set_resp(r.handle(p))
        except Exception: print("  tidak ada:", p)


def stage_B():
    for h in sim.getObjectsInTree(r.handle("/Dobot"), sim.object_shape_type, 0):
        if "suctionCup" not in sim.getObjectAlias(h, 1): set_resp(h)


def stage_C():
    for j in r.joints:
        orig_vel.setdefault(j, sim.getObjectFloatParam(j, sim.jointfloatparam_maxvel))
        sim.setObjectFloatParam(j, sim.jointfloatparam_maxvel, 3.0)


def sweep(label):
    r.start(); r.wait(0.3)
    print(f"\n=== {label} ===")
    for q3 in (0.9, 0.5, 0.3, 0.1, -0.1):
        r.set_joints([-0.9, 0.0, 0.9, 0.0]); r.wait(2.0)
        r.set_joints([-0.9, 0.33, q3, 0.0]); r.wait(3.0)
        q = r.joint_positions()
        print(f" cmd q3={q3:5.2f} -> q3_sim={q[2]:6.3f} (selisih {q[2]-q3:+.3f}) tip_z={r.tip_position()[2]*1000:6.1f}mm")
    r.set_joints([0, 0, 0, 0]); r.wait(1.0); r.stop(); time.sleep(1.5)


try:
    stage_A(); sweep("A: 4 link non-respondable (diubah saat STOP)")
    stage_B(); sweep("B: A + semua shape Dobot non-respondable")
    stage_C(); sweep("C: B + maxVel sendi 3.0 rad/s")
finally:
    if sim.getSimulationState() != sim.simulation_stopped:
        sim.stopSimulation(); time.sleep(1.5)
    for h, v in orig_resp.items(): sim.setObjectInt32Param(h, sim.shapeintparam_respondable, v)
    for j, v in orig_vel.items(): sim.setObjectFloatParam(j, sim.jointfloatparam_maxvel, v)
    print("\n(pengaturan awal dikembalikan)")
