"""Estimasi parameter geometri Dobot dari DATA scene (pasangan q_aktual -> posisi TCP dari simulator).
Dimensi tidak diketik manual: hanya BATAS pencarian optimizer yang ditentukan di sini.

Strategi: untuk setiap kombinasi diskret (tanda s1,s2,s3 dan kopling c in {-1,0,+1}) jalankan
least-squares multi-start; ambil kombinasi dengan sisa terkecil. Loss robust (soft-L1) lalu refit
tanpa outlier (mis. pose yang menabrak objek scene).
"""
import itertools
import numpy as np
from scipy.optimize import least_squares
from kinematics import DobotKinematics

CONT = ["o1", "bx", "by", "o2", "o3", "L1", "L2", "a", "z0"]
LO = np.array([-np.pi, -0.05, -0.05, -np.pi, -np.pi, 0.03, 0.03, -0.15, -0.30])
HI = np.array([+np.pi, +0.05, +0.05, +np.pi, +np.pi, 0.40, 0.40, +0.30, +0.60])


def _make(disc, x):
    s1, s2, s3, c = disc
    d = dict(zip(CONT, x))
    d.update(s1=s1, s2=s2, s3=s3, c=c)
    return d


def _r_positive(disc, x, Q, P):
    """Solusi cermin (jangkauan r<0 dengan azimut +180 deg) cocok di data tapi tak fisik & merusak IK."""
    k = DobotKinematics(_make(disc, x))
    th = k.p["s1"] * Q[:, 0] + k.p["o1"]
    d = P[:, :2] - np.array([k.p["bx"], k.p["by"]])
    return float(np.mean(d[:, 0] * np.cos(th) + d[:, 1] * np.sin(th))) > 0


def _residual(x, disc, Q, P):
    return (DobotKinematics(_make(disc, x)).fk(Q) - P).ravel()


def _fit_combo(disc, Q, P, n_starts, rng, loss="soft_l1"):
    best = None
    for _ in range(n_starts):
        x0 = rng.uniform(LO, HI)
        try:
            sol = least_squares(_residual, x0, args=(disc, Q, P), bounds=(LO, HI),
                                loss=loss, f_scale=0.002, max_nfev=400)
        except Exception:
            continue
        if best is None or sol.cost < best.cost:
            best = sol
    return best


def fit_params(Q, P, n_starts=25, seed=0, inlier_mm=5.0, verbose=True, min_good=12):
    """Q: (N,>=3) sudut sendi aktual [rad]; P: (N,3) posisi TCP dunia [m].
    Return (DobotKinematics, info dict)."""
    Q, P = np.asarray(Q, float), np.asarray(P, float)
    rng = np.random.default_rng(seed)
    combos = list(itertools.product((1, -1), (1, -1), (1, -1), (-1, 0, 1)))
    # tahap 1: seleksi kombinasi diskret (starts sedikit)
    scored = []
    for disc in combos:
        sol = _fit_combo(disc, Q, P, max(6, n_starts // 4), rng)
        if sol is not None and _r_positive(disc, sol.x, Q, P):
            scored.append((sol.cost, disc, sol.x))
    scored.sort(key=lambda t: t[0])
    # tahap 2: perhalus 3 kandidat terbaik
    cands = []
    for cost, disc, x in scored[:3]:
        sol = _fit_combo(disc, Q, P, n_starts, rng)
        if sol is None or sol.cost > cost:
            x_best = x
        else:
            x_best = sol.x
        sol2 = least_squares(_residual, x_best, args=(disc, Q, P), bounds=(LO, HI), loss="soft_l1",
                             f_scale=0.002, max_nfev=2000, xtol=1e-14, ftol=1e-14)
        if _r_positive(disc, sol2.x, Q, P):
            cands.append((sol2.cost, disc, sol2.x))
    cands.sort(key=lambda t: t[0])
    _, disc, x = cands[0]
    # tahap 3: buang outlier, refit kuadrat biasa
    res = np.linalg.norm(_residual(x, disc, Q, P).reshape(-1, 3), axis=1) * 1000
    inl = res <= inlier_mm
    if verbose:
        print(f"[kalibrasi] sebelum buang outlier: median galat {np.median(res):.2f} mm, "
              f"inlier(<={inlier_mm} mm) {int(inl.sum())}/{len(res)}")
    if inl.sum() >= max(min_good, 12) and (~inl).any():
        sol3 = least_squares(_residual, x, args=(disc, Q[inl], P[inl]), bounds=(LO, HI),
                             xtol=1e-15, ftol=1e-15, gtol=1e-15, max_nfev=2000)
        x = sol3.x
    kin = DobotKinematics(_make(disc, x))
    err = np.linalg.norm(kin.fk(Q) - P, axis=1) * 1000
    good = err <= inlier_mm
    if good.sum() < min_good:
        raise RuntimeError(
            f"Kalibrasi gagal: hanya {int(good.sum())}/{len(err)} sampel cocok (<= {inlier_mm} mm), "
            f"median galat {np.median(err):.1f} mm. Data kemungkinan diambil saat lengan belum diam / "
            f"tabrakan, atau model tidak cocok. Jalankan scripts/06_diag_settle.py dan kirim hasilnya.")
    info = {"disc": dict(zip(["s1", "s2", "s3", "c"], disc)), "n": int(len(Q)),
            "n_inlier": int(good.sum()),
            "rms_mm": float(np.sqrt(np.mean(err[good] ** 2))),
            "max_mm": float(err[good].max()), "err_mm": err,
            "runner_up_cost_ratio": (cands[1][0] / max(cands[0][0], 1e-18)) if len(cands) > 1 else None}
    if verbose:
        print(f"kombinasi tanda/kopling: {info['disc']}")
        print({k: round(v, 5) for k, v in kin.p.items()})
        print(f"inlier {info['n_inlier']}/{info['n']}  RMS={info['rms_mm']:.4f} mm  max={info['max_mm']:.4f} mm")
    return kin, info
