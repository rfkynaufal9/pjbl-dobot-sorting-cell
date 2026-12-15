"""Tahap 3 (butir 1): ambil 50 sampel warna per kelas dari vision sensor -> data/color_samples.json.
Sabuk berjalan, spawner menjatuhkan balok acak; tiap beberapa frame saat balok lewat di bawah sensor, hitung
rata-rata RGB piksel balok (piksel jenuh). Label sebenarnya dari alias balok (HANYA untuk pelabelan data latih).
  python scripts/12_collect_color_samples.py --n 50 --speed 0.08 --spawn 2.5
Keluaran: data/color_samples.json ({"red":[[r,g,b],..],..}) dan data/color_samples.csv (r,g,b,cov,label).
"""
import sys, os, json, csv, argparse
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from config import CFG
from robot import Robot
from classifier import ColorClassifier

ap = argparse.ArgumentParser()
ap.add_argument("--n", type=int, default=50, help="sampel per kelas")
ap.add_argument("--speed", type=float, default=0.08)
ap.add_argument("--spawn", type=float, default=2.5)
ap.add_argument("--every", type=int, default=3, help="ambil 1 sampel tiap N step (kurangi sampel kembar)")
ap.add_argument("--max_time", type=float, default=900.0, help="batas waktu simulasi [s]")
a = ap.parse_args()

here = os.path.dirname(os.path.abspath(__file__))
data = os.path.join(here, "..", "data"); os.makedirs(data, exist_ok=True)
clf = ColorClassifier()                                   # hanya dipakai untuk mask piksel balok
r = Robot(CFG)
belt_y = r.position_of(CFG["conveyor"])[1]
cam_xy = r.position_of(CFG["vision_sensor"])[:2]
S = {"red": [], "green": [], "blue": []}; rows = []
r.start(); r.spawn_interval(a.spawn); r.conveyor_speed(a.speed)
k = 0
while min(len(v) for v in S.values()) < a.n and r.sim_time() < a.max_time:
    r.step(); k += 1
    if k % a.every: continue
    img = r.read_camera_rgb()
    m = clf.mask(img); cov = float(m.mean())
    if cov < 0.03: continue
    cube = r.nearest_cube(cam_xy, 0.06)
    if cube is None: continue
    lab = cube[2]
    if lab not in S or len(S[lab]) >= a.n: continue
    rgb = np.asarray(img)[m].mean(0)
    S[lab].append([round(float(x), 2) for x in rgb]); rows.append([*S[lab][-1], round(cov, 3), lab])
r.spawn_interval(0.0); r.conveyor_speed(0.0); r.stop()
print({k: len(v) for k, v in S.items()}, f"| waktu sim {r.sim_time():.0f} s")
if min(len(v) for v in S.values()) < a.n:
    print("PERINGATAN: sampel belum cukup; naikkan --max_time atau turunkan --spawn.")
json.dump(S, open(os.path.join(data, "color_samples.json"), "w"))
with open(os.path.join(data, "color_samples.csv"), "w", newline="") as f:
    w = csv.writer(f); w.writerow(["r", "g", "b", "cov", "label"]); w.writerows(rows)
print("tersimpan: data/color_samples.json, data/color_samples.csv  -> berikutnya: python scripts/13_confusion_matrix.py")
