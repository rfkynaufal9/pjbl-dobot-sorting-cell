"""Tahap 5: sesi sortir, konveyor BERHENTI saat balok tiba di stasiun ambil.
  python scripts/07_run_sorting.py --speed 0.05 --duration 300 --spawn 8
Prasyarat: CoppeliaSim terbuka dgn scene Soal 3 (simulasi STOP), data/dobot_params.json dari 04_calibrate_fk.py.
Opsional: data/color_samples.json (50 sampel/kelas) -> centroid klasifikator; tanpa itu dipakai centroid default.
Keluaran: logs/sort_v<speed>_<waktu>.csv (satu baris per balok, termasuk yang gagal) + ringkasan di terminal.
"""
import sys, os, json, argparse
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from config import CFG
from robot import Robot
from kinematics import DobotKinematics
from classifier import ColorClassifier
from logger import CsvLogger
from sorter import SortingCell

ap = argparse.ArgumentParser()
ap.add_argument("--speed", type=float, default=0.05, help="kecepatan sabuk [m/s]")
ap.add_argument("--duration", type=float, default=300.0, help="lama sesi [s simulasi]")
ap.add_argument("--spawn", type=float, default=8.0, help="selang munculnya balok [s]; >= waktu siklus")
args = ap.parse_args()

here = os.path.dirname(os.path.abspath(__file__))
data = os.path.join(here, "..", "data")
kin = DobotKinematics.load(os.path.join(data, "dobot_params.json"))
samples = os.path.join(data, "color_samples.json")
clf = ColorClassifier.from_samples_json(samples) if os.path.exists(samples) else ColorClassifier()
print("klasifikator:", "centroid dari sampel" if os.path.exists(samples) else "centroid DEFAULT (belum ada sampel)")

r = Robot(CFG)
r.start()
log = CsvLogger(os.path.join(here, "..", CFG["csv_dir"]), f"sort_v{args.speed}")
cell = SortingCell(r, kin, clf, log, CFG, args.speed, session=f"v{args.speed}")
try:
    summary = cell.run(args.duration, args.spawn)
finally:
    r.stop()
print(json.dumps(summary, indent=2))
with open(os.path.splitext(log.path)[0] + "_summary.json", "w") as f:
    json.dump(summary, f, indent=2)
print("log:", log.path)
