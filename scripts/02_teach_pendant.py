"""Teach pendant sederhana (MP3): jog sendi, simpan pose bernama ke data/taught_poses.json.
Perintah: j<idx> <derajat>   contoh: j0 5   | save <nama> | list | suction on/off | q"""
import sys, os, json, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from config import CFG
from robot import Robot

OUT = os.path.join(os.path.dirname(__file__), "..", "data", "taught_poses.json")
r = Robot(CFG); r.start()
poses = json.load(open(OUT)) if os.path.exists(OUT) else {}
print("limit sendi (rad):\n", r.joint_limits())
while True:
    r.step(20)
    cmd = input("> ").split()
    if not cmd: continue
    if cmd[0] == "q": break
    if cmd[0].startswith("j"):
        r.jog(int(cmd[0][1:]), np.deg2rad(float(cmd[1])))
    elif cmd[0] == "save":
        poses[cmd[1]] = r.joint_positions().tolist()
        json.dump(poses, open(OUT, "w"), indent=2); print("tersimpan", cmd[1])
    elif cmd[0] == "list": print(poses)
    elif cmd[0] == "suction": r.suction(cmd[1] == "on")
    r.step(40)
    print("q =", np.round(r.joint_positions(), 4), " tip =", np.round(r.tip_position(), 4))
r.stop()
