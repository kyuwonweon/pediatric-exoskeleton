import os
"""Re-synced replay: reset the sim to the measured angle and speed at every real state switch, then let it run one
state segment against the drive's logged target (theta_des) with tau = K (theta_des - q) - B qd.

This takes the state machine and the PVT buffer out of the loop, so whatever error is left inside a segment is
the plant model (inertia, friction, gravity). Usage: resync_cycles.py MODEL.xml [ARMATURE_SCALE ...]
"""
import glob, os, sys, numpy as np, pandas as pd, mujoco
from scipy.signal import savgol_filter

LOGS = sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "usb_logs", "20261026-*.csv")))
FS = 50.0

def run_trial(m, f):
    mid = os.path.basename(f)[18]
    run = pd.read_csv(f); run = run[run.run == 1].reset_index(drop=True)
    t = (run.board_ms - run.board_ms[0]).values / 1000
    K, B, dt = run.groupby(["K", "B", "dt"]).size().idxmax()
    q = run.pos.values; qd = savgol_filter(q, 9, 3, deriv=1, delta=1 / FS); ref = run.theta_des.values
    tau_real = savgol_filter(run.tau_des.values, 9, 3)
    jnt = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"hip_id{mid}")
    i, v = m.jnt_qposadr[jnt], m.jnt_dofadr[jnt]
    a = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"motor_id{mid}")
    d = mujoco.MjData(m)
    sw = np.flatnonzero(np.diff(run.state.values) != 0) + 1
    rms, lag, trms = [], [], []
    for s, e in zip(sw[:-1], sw[1:]):
        mujoco.mj_resetData(m, d); d.qpos[i] = np.radians(q[s]); d.qvel[v] = np.radians(qd[s])
        tt = t[s:e] - t[s]; qs = np.empty(len(tt)); ts_ = np.empty(len(tt)); k = 0
        while k < len(tt):
            if d.time >= tt[k] - 1e-9:
                qs[k] = np.degrees(d.qpos[i]); k += 1
            r = np.interp(d.time, tt, ref[s:e])
            d.ctrl[a] = K * (r - np.degrees(d.qpos[i])) - B * np.degrees(d.qvel[v])
            if k and k <= len(tt): ts_[k - 1] = d.ctrl[a]
            mujoco.mj_step(m, d)
        qr = q[s:e]
        rms.append(np.sqrt(np.mean((qs - qr) ** 2)))
        trms.append(np.sqrt(np.mean((ts_ - tau_real[s:e]) ** 2)))
        # time shift (s) that best lines the sim up with the real angle; + means the sim is behind
        shifts = np.arange(-10, 11)
        err = [np.mean((np.roll(qs, -n)[10:-10] - qr[10:-10]) ** 2) if len(qr) > 25 else np.inf for n in shifts]
        lag.append(shifts[int(np.argmin(err))] / FS)
    return os.path.basename(f)[16:-4], K, B, dt, np.median(rms), np.median(lag), np.median(trms), len(rms)

base = sys.argv[1]; scales = [float(x) for x in sys.argv[2:]] or [1.0]
for sc in scales:
    m = mujoco.MjModel.from_xml_path(base); m.dof_armature[:] *= sc
    print(f"== {os.path.basename(base)}  armature x{sc}")
    print(f"{'trial':18s} {'K':>4s} {'B':>5s} {'dt':>4s}  segs  angle_rms  lag(s, +=sim behind)  torque_rms")
    R = [run_trial(m, f) for f in LOGS]
    for n, K, B, dt, r, l, tr, ns in R:
        print(f"{n:18s} {K:4.1f} {B:5.2f} {dt:4.1f}  {ns:4d}  {r:6.2f} deg   {l:+.2f}                 {tr:.2f} Nm")
    print(f"{'median':18s} {'':16s}        {np.median([x[4] for x in R]):6.2f} deg   {np.median([x[5] for x in R]):+.2f}                 {np.median([x[6] for x in R]):.2f} Nm")
