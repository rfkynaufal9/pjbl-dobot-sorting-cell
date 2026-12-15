"""Diagnostik Dobot: (1) mode kendali sendi, (2) dump script bawaan (cari nama sinyal suction),
(3) uji gerak untuk arah sendi + data kalibrasi FK. Hasil -> data/inspect_motion.csv dan data/*_script.txt
Jalankan setelah scene dibangun (simulasi STOP; skrip ini yang menyalakannya)."""
import sys, os, csv, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from config import CFG
from robot import Robot

here = os.path.dirname(os.path.abspath(__file__))
data = os.path.join(here, "..", "data"); os.makedirs(data, exist_ok=True)
r = Robot(CFG); sim = r.sim

print("== 1. Mode kendali sendi ==")
for p in CFG["joints"]:
    h = r.handle(p)
    try: mode = sim.getJointMode(h)
    except Exception: mode = "?"
    try: dyn = sim.getObjectInt32Param(h, sim.jointintparam_dynctrlmode)
    except Exception: dyn = "?"
    try: force = sim.getJointTargetForce(h)
    except Exception: force = "?"
    print(f"{p:18s} jointMode={mode} dynCtrlMode={dyn} maxForce={force}")

print("\n== 2. Script bawaan (cari nama sinyal) ==")
for path, fname in [("/Dobot/Script", "dobot_script.txt"), ("/Dobot/suctionCup/Script", "suction_script.txt")]:
    code = None
    try:
        h = sim.getObject(path)
        try: code = sim.getScriptStringParam(h, sim.scriptstringparam_text)
        except Exception:
            code = sim.getScriptStringParam(sim.getScript(sim.scripttype_simulation, sim.getObjectParent(h)),
                                            sim.scriptstringparam_text)
    except Exception as e:
        print(path, "-> gagal dibaca:", e)
    if code:
        open(os.path.join(data, fname), "w", encoding="utf-8").write(code)
        hits = [l.strip() for l in code.splitlines() if "ignal" in l or "Signal" in l]
        print(f"{path}: {len(code.splitlines())} baris, disimpan ke data/{fname}")
        for l in hits[:25]: print("   ", l)

print("\n== 3. Uji gerak (simulasi dinyalakan) ==")
r.start(); r.wait(0.5)
piv_names = list(CFG["pivots"])
header = ["name", "q1c", "q2c", "q3c", "q4c", "q1", "q2", "q3", "q4", "tx", "ty", "tz"] + \
         [f"{n.split('/')[-1]}_{a}" for n in piv_names for a in "xyz"]
tests = [("home", [0, 0, 0, 0]), ("q1=+0.5", [0.5, 0, 0, 0]), ("q1=-0.5", [-0.5, 0, 0, 0]),
         ("q4=+0.5", [0, 0, 0, 0.5])]
for q2 in (0.3, 0.6, 0.9):
    for q3 in (0.0, 0.3, 0.6):
        tests.append((f"q2={q2},q3={q3}", [0, q2, q3, 0]))
rows = []
for name, q in tests:
    r.set_joints(q); r.wait(2.0)
    qa, tip = r.joint_positions(), r.tip_position()
    piv = np.concatenate([r.position_of(n) for n in piv_names])
    rows.append([name, *q, *np.round(qa, 4), *np.round(tip, 4), *np.round(piv, 4)])
    print(f"{name:16s} q_aktual={np.round(qa,3)}  tip(world)={np.round(tip,4)}")
r.set_joints([0, 0, 0, 0]); r.wait(1.0); r.stop()
with open(os.path.join(data, "inspect_motion.csv"), "w", newline="") as f:
    w = csv.writer(f); w.writerow(header); w.writerows(rows)
print("\nTersimpan: data/inspect_motion.csv")
