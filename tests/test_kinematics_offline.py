"""Uji OFFLINE (tanpa CoppeliaSim): kebenaran matematika FK/IK dan kalibrasi pada data sintetis.
Jalankan: python tests/test_kinematics_offline.py"""
import sys, os, time
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from kinematics import DobotKinematics
from calibration import fit_params

TRUTH = dict(s1=1, o1=0.0, bx=0.0, by=0.0, s2=-1, o2=0.35, s3=1, o3=-0.12, c=1,
             L1=0.135, L2=0.147, a=0.061, z0=0.09)       # nilai SINTETIS hanya untuk uji
LIM = np.array([[-1.57, 1.57], [-0.2, 1.5], [-0.9, 1.2], [-3.0, 3.0]])


def rand_q(rng, n, frac=1.0):
    mid, half = LIM.mean(1), (LIM[:, 1] - LIM[:, 0]) / 2 * frac
    return mid + rng.uniform(-1, 1, (n, 4)) * half

def test_roundtrip():
    kin = DobotKinematics(TRUTH, LIM); rng = np.random.default_rng(1)
    n_ok, errs = 0, []
    n_phys = 0
    for q in rand_q(rng, 3000):
        p = kin.fk(q)
        if np.hypot(p[0], p[1]) < 0.03 or abs(np.arctan2(p[1], p[0])) > 1.5:
            continue          # r<0 / dekat singular: azimut berbalik, tak fisik (q1 di luar batas)
        n_phys += 1
        qi = kin.ik(p, q4=q[3], q_ref=q)     # HARUS selalu ada solusi (q asal membuktikannya)
        n_ok += 1; errs.append(np.linalg.norm(kin.fk(qi) - p))
    errs = np.array(errs)
    print(f"[roundtrip fk(ik(p))=p] {n_ok}/{n_phys} titik, galat max = {errs.max():.2e} m")
    assert n_ok == n_phys and n_ok > 1500 and errs.max() < 1e-9
    # IK dengan q_ref harus kembali ke q asal (solusi dekat)
    q = np.array([0.3, 0.5, 0.4, 0.0]); qi = kin.ik(kin.fk(q), q_ref=q)
    assert np.allclose(qi[:3], q[:3], atol=1e-8), (qi, q)

def test_unreachable():
    kin = DobotKinematics(TRUTH, LIM)
    for p in ([2, 0, 0.1], [0, 0, 0.0]):
        try: kin.ik(p); raise AssertionError("harusnya ditolak")
        except ValueError: pass
    print("[unreachable] ditolak dengan benar")

def test_calibration():
    kin = DobotKinematics(TRUTH, LIM); rng = np.random.default_rng(2)
    Q = rand_q(rng, 80, 0.6); Q[:, 3] = 0
    P = kin.fk(Q) + rng.normal(0, 0.0002, (80, 3))       # noise 0.2 mm
    Q[:5] += 0.0; P[:3] += 0.05                           # 3 outlier (tabrakan)
    t = time.time(); fit, info = fit_params(Q, P, n_starts=20, verbose=True)
    print(f"[kalibrasi] {time.time()-t:.1f} s")
    Qt = rand_q(np.random.default_rng(9), 500, 0.95)
    e = np.linalg.norm(fit.fk(Qt) - kin.fk(Qt), axis=1) * 1000
    print(f"[kalibrasi] galat generalisasi pose baru: mean={e.mean():.3f} mm max={e.max():.3f} mm")
    assert e.max() < 1.0

if __name__ == "__main__":
    test_roundtrip(); test_unreachable(); test_calibration(); print("SEMUA UJI OFFLINE LULUS")
