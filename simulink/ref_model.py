"""Model referensi (Python) logika sortir + waktu konveyor -- logika SAMA dengan model Simulink/Stateflow.
Dipakai untuk memeriksa logika dan memprediksi throughput sebelum/sesudah model Simulink dijalankan.
Waktu kerja robot per warna (T_work) diambil dari median log CoppeliaSim (cycle_time_s) dikurangi waktu berjalan-setengah-sisi dan settle.

  python simulink/ref_model.py --speed 0.05 --spawn 17 --duration 300 [--log "logs/sort_v*.csv"]
"""
import argparse, csv, glob, os
import numpy as np

DEFAULT_CYCLE = {"red": 10.8, "green": 12.1, "blue": 13.4}     # median dari sesi 5 menit v=0.05 (cycle_time_s)


def work_from_logs(pattern, block=0.03, stop_settle=0.3):
    """T_work[warna] = median(cycle_time_s - (block/2)/v - stop_settle) dari baris yang picked=1."""
    rows = []
    for fp in glob.glob(pattern):
        for r in csv.DictReader(open(fp)):
            if r["trial"] != "SUMMARY" and r["picked"] == "1" and r["cycle_time_s"]:
                rows.append((r["true_color"], float(r["cycle_time_s"]), float(r["belt_speed"])))
    out = {}
    for c in ("red", "green", "blue"):
        v = [t - block / 2 / s - stop_settle for col, t, s in rows if col == c]
        if v: out[c] = float(np.median(v))
    return out


def simulate(v, T_spawn, duration, T_work, x_spawn=0.50, x_pick=0.15, x_end=-0.20, block=0.03,
             t_first=1.0, stop_settle=0.3, dt=0.01, seed=42, n_max=60):
    rng = np.random.default_rng(seed)
    colors = ["red", "green", "blue"]
    x = np.full(n_max, np.nan); col = [None] * n_max
    state, t_state, cur = "IDLE", 0.0, None
    prox_prev, nxt, n = False, t_first, 0
    sorted_n, missed, picks = 0, 0, []
    belt = 1.0
    t = 0.0
    while t < duration:
        if t >= nxt and T_spawn > 0:
            i = np.where(np.isnan(x))[0][0]; x[i] = x_spawn; col[i] = colors[rng.integers(3)]; n += 1; nxt = t + T_spawn
        if belt:
            x = x - v * dt
            for i in np.where(x <= x_end)[0]: missed += 1; x[i] = np.nan
        inside = np.where((x <= x_pick + block / 2) & (x > x_pick - block / 2))[0]
        prox = len(inside) > 0 and state == "IDLE"
        rising, prox_prev = prox and not prox_prev, prox
        t_state += dt
        if state == "IDLE" and rising:
            state, t_state, cur = "APPROACH", 0.0, inside[0]
        elif state == "APPROACH" and t_state >= block / 2 / v:
            state, t_state, belt = "SETTLE", 0.0, 0.0
        elif state == "SETTLE" and t_state >= stop_settle:
            state, t_state = "WORK", 0.0
        elif state == "WORK" and t_state >= T_work[col[cur]]:
            sorted_n += 1; picks.append(t); x[cur] = np.nan
            state, t_state, belt, prox_prev = "IDLE", 0.0, 1.0, True
        t += dt
    return {"belt_speed": v, "spawned": n, "sorted": sorted_n, "missed": missed,
            "throughput_per_min": round(sorted_n / (duration / 60), 2)}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--speed", type=float, default=0.05); ap.add_argument("--spawn", type=float, default=17.0)
    ap.add_argument("--duration", type=float, default=300.0); ap.add_argument("--log", default=None)
    a = ap.parse_args()
    here = os.path.dirname(os.path.abspath(__file__))
    tw = {c: v - 0.015 / a.speed - 0.3 for c, v in DEFAULT_CYCLE.items()}
    if a.log:
        tw.update(work_from_logs(os.path.join(here, "..", a.log) if not os.path.isabs(a.log) else a.log))
    print("T_work [s]:", {k: round(v, 2) for k, v in tw.items()})
    print(simulate(a.speed, a.spawn, a.duration, tw))
