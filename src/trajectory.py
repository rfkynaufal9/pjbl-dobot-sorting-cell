"""Trajektori MoveJ / MoveL dengan profil quintic (posisi, kecepatan, percepatan mulus di ujung segmen).
Murni numpy, TIDAK memanggil simulator.

  s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5,  tau = t/T   ->  kecepatan puncak = 1.875 * jarak / T
  maka durasi segmen  T = max(T_min, 1.875 * jarak / v_puncak)
"""
import numpy as np

PEAK = 1.875


def quintic(tau):
    tau = np.clip(tau, 0.0, 1.0)
    return 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5


def seg_time(dist, vmax, tmin):
    return max(float(tmin), PEAK * float(dist) / float(vmax))


def _times(T, dt):
    return np.linspace(0.0, T, max(2, int(np.ceil(T / dt)) + 1))


def movej(q0, q1, vmax, dt, tmin=0.35):
    """Interpolasi ruang sendi q0 -> q1. Return (t (N,), Q (N,4))."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    dist = float(np.max(np.abs(q1 - q0)))
    if dist < 1e-9:
        return np.array([0.0]), q0[None, :]
    T = seg_time(dist, vmax, tmin)
    t = _times(T, dt)
    return t, q0 + quintic(t / T)[:, None] * (q1 - q0)


def movel(kin, p0, p1, q0, vlin, dt, tmin=0.35):
    """Garis lurus Kartesius p0 -> p1 (profil quintic), IK tiap titik dengan q_ref = titik sebelumnya
    agar tidak loncat antar solusi siku. Return (t, Q)."""
    p0, p1, q0 = (np.asarray(a, float) for a in (p0, p1, q0))
    dist = float(np.linalg.norm(p1 - p0))
    if dist < 1e-9:
        return np.array([0.0]), q0[None, :]
    T = seg_time(dist, vlin, tmin)
    t = _times(T, dt)
    Q, qref = [], q0
    for s in quintic(t / T):
        qref = kin.ik(p0 + s * (p1 - p0), q4=q0[3], q_ref=qref)
        Q.append(qref)
    return t, np.array(Q)
