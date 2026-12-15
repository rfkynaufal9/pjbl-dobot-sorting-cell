"""Diagnostik: sendi 3 tertahan (selisih q tetap) -> uji gain PID posisi sendi. Tanpa balok, tanpa sabuk.
Urutan: HOME -> pose siap (z_travel) -> turun ke z_grasp -> naik ke z_travel, mencetak q_perintah vs q_sim
dan z ujung tiap 0.25 s. Diulang untuk beberapa pengaturan gain P/I sendi. Jalankan dgn simulasi STOP.
  python scripts/08_diag_lift.py
Kirim seluruh output ke asisten."""
import sys, os
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from config import CFG
from robot import Robot
from kinematics import DobotKinematics
import trajectory as tj

here = os.path.dirname(os.path.abspath(__file__))
kin = DobotKinematics.load(os.path.join(here, "..", "data", "dobot_params.json"))
r = Robot(CFG); sim = r.sim
r.spawn_interval(0.0)
r.start(); r.wait(0.5)

belt_top = r.object_top_z(CFG["conveyor"])
px, by = r.position_of(CFG["proximity_sensor"])[0], r.position_of(CFG["conveyor"])[1]
z_g = belt_top + CFG["block_size"]
z_t = z_g + CFG["approach_h"]
p_up, p_dn = np.array([px, by, z_t]), np.array([px, by, z_g])
dt = max(r.dt(), 0.02)
forces0 = [sim.getJointTargetForce(j) for j in r.joints]
print("gaya maks sendi awal:", np.round(forces0, 3).tolist(), " dt =", r.dt())
print("p_up =", p_up.round(3).tolist(), " p_dn =", p_dn.round(3).tolist())


def move(q0, q1=None, p1=None, vlin=None, label=""):
    if p1 is not None:
        t, Q = tj.movel(kin, kin.fk(q0), p1, q0, vlin or CFG["lin_speed"], dt, CFG["min_seg_time"])
    else:
        t, Q = tj.movej(q0, q1, CFG["joint_speed"], dt, CFG["min_seg_time"])
    r.execute_joint_traj(t, Q)
    return Q[-1]


def watch(qc, label, secs=3.0):
    t0 = r.sim_time(); nxt = 0.0
    while r.sim_time() - t0 < secs:
        r.step()
        if r.sim_time() - t0 >= nxt:
            q = r.joint_positions()
            print(f"   {label} t={r.sim_time()-t0:4.2f} q_sim={np.round(q[:3],3).tolist()} "
                  f"err_q={np.round(q[:3]-qc[:3],3).tolist()} tip_z={r.tip_position()[2]*1000:6.1f}mm")
            nxt += 1.0


def pid_get(h):
    out = []
    for nm in ("pid_p", "pid_i", "pid_d"):
        try: out.append(sim.getObjectFloatParam(h, getattr(sim, "jointfloatparam_" + nm)))
        except Exception as e: out.append(None)
    return out

def pid_set(h, p, i):
    sim.setObjectFloatParam(h, sim.jointfloatparam_pid_p, p)
    sim.setObjectFloatParam(h, sim.jointfloatparam_pid_i, i)

orig = [pid_get(j) for j in r.joints]
print("PID awal (P,I,D) per sendi:", orig)
for j in r.joints:
    try: print("   dynCtrlMode =", sim.getObjectInt32Param(j, sim.jointintparam_dynctrlmode))
    except Exception as e: print("   dynCtrlMode ?", e)

# (pengali P, I = k * P_baru)
for pm, ik in [(1, 0), (5, 0), (20, 0), (5, 0.5), (5, 2), (20, 2)]:
    for j, (p0, i0, d0) in zip(r.joints, orig):
        if p0 is None: continue
        pid_set(j, p0 * pm, p0 * pm * ik)
    print(f"\n=== P x{pm}, I = {ik} x P ===")
    r.set_joints(np.zeros(4)); r.wait(2.0)
    qc = np.array(r.joint_positions())
    q_ready = kin.ik(p_up, q_ref=qc)
    qc = move(qc, q1=q_ready); watch(qc, "ke-siap ", 3.0)
    qc = move(qc, p1=p_dn); watch(qc, "turun   ", 2.0)
    qc = move(qc, p1=p_up); watch(qc, "naik    ", 3.0)
for j, (p0, i0, d0) in zip(r.joints, orig):
    if p0 is not None: pid_set(j, p0, i0 or 0.0)
r.set_joints(np.zeros(4)); r.wait(1.0); r.stop()
