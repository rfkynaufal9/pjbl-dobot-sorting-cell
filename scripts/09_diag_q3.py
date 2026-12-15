"""Diagnostik 2: apakah sendi 3 (motor3) benar-benar mengikuti perintah? Dan apa yang dilakukan script bawaan Dobot?
Bagian A: parameter sendi + baris script bawaan yang menyentuh sendi.
Bagian B: untuk beberapa q2, perintahkan q3 ke beberapa nilai, cetak q3 aktual pada 0.5/1/2/4 s.
Jalankan dgn simulasi STOP:  python scripts/09_diag_q3.py   (kirim SELURUH output)"""
import sys, os
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from config import CFG
from robot import Robot

r = Robot(CFG); sim = r.sim
r.spawn_interval(0.0)

print("== A1. Parameter sendi ==")
for p in CFG["joints"] + ["/Dobot/auxMotor1", "/Dobot/auxMotor2"]:
    try:
        h = r.handle(p)
    except Exception as e:
        print(p, "tidak ada"); continue
    info = {}
    for nm, getter in [("jointMode", lambda: sim.getJointMode(h)),
                       ("dynCtrl", lambda: sim.getObjectInt32Param(h, sim.jointintparam_dynctrlmode)),
                       ("ctrlEnabled", lambda: sim.getObjectInt32Param(h, sim.jointintparam_ctrl_enabled)),
                       ("motorEnabled", lambda: sim.getObjectInt32Param(h, sim.jointintparam_motor_enabled)),
                       ("maxForce", lambda: sim.getJointTargetForce(h)),
                       ("maxVel", lambda: sim.getObjectFloatParam(h, sim.jointfloatparam_maxvel)),
                       ("customCtrl", lambda: sim.getObjectInt32Param(h, sim.jointintparam_dynvelocitymode) if hasattr(sim, "jointintparam_dynvelocitymode") else "-"),
                       ("interval", lambda: sim.getJointInterval(h))]:
        try: info[nm] = getter()
        except Exception as e: info[nm] = "?"
    print(f"{p:20s}", info)

print("\n== A2. Baris script bawaan yang menyentuh sendi ==")
for path in ("/Dobot/Script", "/Dobot"):
    code = None
    try:
        h = sim.getObject(path)
        try: code = sim.getScriptStringParam(h, sim.scriptstringparam_text)
        except Exception:
            code = sim.getScriptStringParam(sim.getScript(sim.scripttype_simulation, h), sim.scriptstringparam_text)
    except Exception as e:
        print(path, "-> gagal:", str(e)[:80])
    if code:
        lines = code.splitlines()
        print(f"{path}: {len(lines)} baris")
        keys = ("setJoint", "TargetPosition", "TargetVelocity", "motor", "Motor", "setJointMaxForce", "maxVel", "callback")
        for n, l in enumerate(lines, 1):
            if any(k in l for k in keys):
                print(f"  {n:4d}: {l.strip()[:150]}")
        open(os.path.join(os.path.dirname(__file__), "..", "data", "dobot_script_full.txt"), "w", encoding="utf-8").write(code)
        break

print("\n== B. Respons q3 terhadap perintah (q1=-0.9) ==")
r.start(); r.wait(0.5)
for q2 in (0.333, 0.474, 0.7):
    for q3 in (-0.1, 0.19, 0.5, 0.8, 1.1):
        r.set_joints([-0.9, 0.0, 0.0, 0.0]); r.wait(2.0)
        r.set_joints([-0.9, q2, q3, 0.0])
        t0, out, marks = r.sim_time(), [], [0.5, 1.0, 2.0, 4.0]
        while marks:
            r.step()
            if r.sim_time() - t0 >= marks[0]:
                q = r.joint_positions(); out.append(f"{marks.pop(0)}s:q2={q[1]:.3f},q3={q[2]:.3f}")
        print(f"cmd q2={q2:.3f} q3={q3:5.2f} -> " + " | ".join(out) + f" | tip_z={r.tip_position()[2]*1000:.1f}mm")
r.set_joints([0, 0, 0, 0]); r.wait(1.0); r.stop()
