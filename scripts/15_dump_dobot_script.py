"""Diagnostik 5: ambil SEMUA script yang menempel pada model /Dobot (simulation/child/customization), simpan ke
data/dobot_script_<n>.txt, lalu cetak baris yang menyentuh sendi/gaya/batas. Juga cetak parameter kontrol motor3.
Simulasi STOP.   python scripts/15_dump_dobot_script.py     (kirim SELURUH output)
"""
import sys, os, re
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from config import CFG
from robot import Robot

r = Robot(CFG); sim = r.sim
here = os.path.dirname(os.path.abspath(__file__)); data = os.path.join(here, "..", "data"); os.makedirs(data, exist_ok=True)


def attr(name):
    return getattr(sim, name, None)


types = [(n, attr(n)) for n in ("scripttype_simulation", "scripttype_customization", "scripttype_child",
                                "scripttype_main", "scripttype_sandbox") if attr(n) is not None]
root = r.handle("/Dobot")
objs = [root] + list(sim.getObjectsInTree(root, sim.handle_all, 0))
print(f"{len(objs)} objek di bawah /Dobot; tipe script dicoba: {[n for n, _ in types]}")
found, seen = [], set()
for h in objs:
    for tname, t in types:
        try:
            s = sim.getScript(t, h)
            if s in (-1, None): continue
            code = sim.getScriptStringParam(s, sim.scriptstringparam_text)
        except Exception:
            continue
        if not code or (s in seen): continue
        seen.add(s); found.append((sim.getObjectAlias(h, 1), tname, code))
print(f"script ditemukan: {len(found)}")
pat = re.compile(r"motor3|limit|interval|[Ff]orce|callback|maxVel|setJoint|TargetPosition|TargetVelocity|setObjectInt32Param|jointintparam|ctrl", re.I)
for i, (alias, tname, code) in enumerate(found):
    fp = os.path.join(data, f"dobot_script_{i}.txt"); open(fp, "w", encoding="utf-8").write(code)
    lines = code.splitlines()
    print(f"\n--- [{i}] {alias} ({tname}) {len(lines)} baris -> {os.path.relpath(fp, os.path.join(here, '..'))}")
    for n, l in enumerate(lines, 1):
        if pat.search(l): print(f"  {n:4d}: {l.strip()[:160]}")

print("\n--- parameter motor3 & aux ---")
for p in ("/Dobot/motor2", "/Dobot/motor3", "/Dobot/auxMotor1", "/Dobot/auxMotor2", "/Dobot/auxJoint"):
    try: h = r.handle(p)
    except Exception: print(p, "tidak ada"); continue
    info = {}
    for nm, g in [("type", lambda: sim.getJointType(h)), ("mode", lambda: sim.getJointMode(h)),
                  ("dynCtrl", lambda: sim.getObjectInt32Param(h, sim.jointintparam_dynctrlmode)),
                  ("ctrlEn", lambda: sim.getObjectInt32Param(h, sim.jointintparam_ctrl_enabled)),
                  ("limitsHard", lambda: sim.getObjectInt32Param(h, sim.jointintparam_limit_enabled) if hasattr(sim, "jointintparam_limit_enabled") else "-"),
                  ("interval", lambda: sim.getJointInterval(h)),
                  ("maxForce", lambda: sim.getJointTargetForce(h)),
                  ("pid_p", lambda: sim.getObjectFloatParam(h, sim.jointfloatparam_pid_p)),
                  ("pid_i", lambda: sim.getObjectFloatParam(h, sim.jointfloatparam_pid_i)),
                  ("pid_d", lambda: sim.getObjectFloatParam(h, sim.jointfloatparam_pid_d)),
                  ("maxVel", lambda: sim.getObjectFloatParam(h, sim.jointfloatparam_maxvel))]:
        try: info[nm] = g()
        except Exception: info[nm] = "?"
    print(f"{p:18s}", info)
