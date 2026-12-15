"""Tahap 3 (butir 3): bukti akurasi klasifikasi warna dengan confusion matrix. Tanpa simulator.
Mode 1 (default): leave-one-out nearest-centroid dari data/color_samples.json (tiap sampel diuji pada centroid
                  yang dihitung TANPA sampel itu, jadi bukan menguji data latih sendiri).
Mode 2 (--logs):  confusion matrix dari log sesi sortir (kolom true_color vs pred_color).
  python scripts/13_confusion_matrix.py
  python scripts/13_confusion_matrix.py --logs logs/sort_v0.05_*.csv
Keluaran: data/confusion_matrix.(csv|png), data/classification_summary.json
"""
import sys, os, json, csv, glob, argparse
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from classifier import ColorClassifier, chroma

LABELS = ["red", "green", "blue"]
ap = argparse.ArgumentParser()
ap.add_argument("--logs", nargs="*", default=None)
ap.add_argument("--samples", default=None)
a = ap.parse_args()
here = os.path.dirname(os.path.abspath(__file__)); data = os.path.join(here, "..", "data")

pairs = []
if a.logs:
    for pat in a.logs:
        for fp in glob.glob(pat):
            for row in csv.DictReader(open(fp)):
                if row["trial"] != "SUMMARY" and row["true_color"] and row["pred_color"]:
                    pairs.append((row["true_color"], row["pred_color"]))
    src = "log sesi sortir"
else:
    S = json.load(open(a.samples or os.path.join(data, "color_samples.json")))
    for lab in LABELS:
        others = {k: [chroma(s) for s in v] for k, v in S.items()}
        for i, s in enumerate(S[lab]):
            train = {k: (v if k != lab else [x for j, x in enumerate(v) if j != i]) for k, v in S.items()}
            clf = ColorClassifier.from_samples(train)
            pairs.append((lab, clf.predict_feature(s)))
    src = "leave-one-out dari sampel sensor"

M = np.zeros((3, 3), int)
for t, p in pairs:
    M[LABELS.index(t), LABELS.index(p)] += 1
n = int(M.sum()); acc = 100 * np.trace(M) / max(n, 1)
print(f"sumber: {src}, n={n}")
print("baris = sebenarnya, kolom = prediksi")
print("          " + " ".join(f"{l:>6s}" for l in LABELS))
for i, l in enumerate(LABELS):
    print(f"{l:>8s}  " + " ".join(f"{M[i, j]:6d}" for j in range(3)))
prec = {l: round(float(100 * M[i, i] / max(M[:, i].sum(), 1)), 1) for i, l in enumerate(LABELS)}
rec = {l: round(float(100 * M[i, i] / max(M[i].sum(), 1)), 1) for i, l in enumerate(LABELS)}
print(f"akurasi = {acc:.1f} %  (target >= 98 %)  precision={prec}  recall={rec}")

with open(os.path.join(data, "confusion_matrix.csv"), "w", newline="") as f:
    w = csv.writer(f); w.writerow(["true\\pred", *LABELS]); [w.writerow([l, *M[i]]) for i, l in enumerate(LABELS)]
json.dump({"source": src, "n": n, "accuracy_pct": round(acc, 2), "precision_pct": prec, "recall_pct": rec,
           "matrix": M.tolist(), "labels": LABELS}, open(os.path.join(data, "classification_summary.json"), "w"), indent=2)
try:
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(4.2, 3.8)); ax.imshow(M, cmap="Blues")
    ax.set_xticks(range(3), LABELS); ax.set_yticks(range(3), LABELS)
    ax.set_xlabel("prediksi"); ax.set_ylabel("sebenarnya"); ax.set_title(f"Confusion matrix (akurasi {acc:.1f}%)")
    for i in range(3):
        for j in range(3): ax.text(j, i, M[i, j], ha="center", va="center", color="k" if M[i, j] < M.max() / 2 else "w")
    fig.tight_layout(); fig.savefig(os.path.join(data, "confusion_matrix.png"), dpi=150)
except Exception as e:
    print("(plot dilewati:", e, ")")
