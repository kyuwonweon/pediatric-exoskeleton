"""Check the MuJoCo exo bench model against the recorded hanging-bench trials.

Usage:  python validate_exo_bench.py MODEL.xml BENCH_NPZ_DIR OUT.png

1. Inverse dynamics: feed each recorded motion (angle, speed, acceleration) to mj_inverse and compare the torque
   MuJoCo says the motor needed with the measured torque (current x Kt).
2. Forward dynamics: start from the recorded state, drive the motor with the measured torque for a short window,
   and compare the simulated angle with the recorded one. Windows restart from the recording every H seconds, since
   any open-loop torque replay drifts eventually.
BENCH_NPZ_DIR holds one npz per bag with the robot_state/ctrl_state topics (made by read_bench.py).
"""

import glob
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from scipy.signal import savgol_filter

model_path, bench, out = sys.argv[1:4]
KT = 1.04
SIGN = {"1": 1.0, "2": -1.0}  # current sign per motor, from the 2026-10-23 friction sign test
HORIZONS = (0.25, 0.5)

m = mujoco.MjModel.from_xml_path(model_path)
d = mujoco.MjData(m)
dof = {mid: m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"hip_id{mid}")] for mid in "12"}
act = {mid: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"motor_id{mid}") for mid in "12"}


def load(path, mid):
    z = np.load(path)
    r, c = z[f"robot_state_CubeMars_id{mid}"], z[f"ctrl_state_CubeMars_id{mid}"]
    n = min(len(r), len(c))
    t = r[:n, 1] - r[0, 1]
    q = np.radians(r[:n, 2])
    fs = 1 / np.median(np.diff(t))
    return dict(t=t, q=q, qs=savgol_filter(q, 9, 3), qd=savgol_filter(q, 9, 3, deriv=1, delta=1 / fs),
                qdd=savgol_filter(q, 15, 3, deriv=2, delta=1 / fs), tau=SIGN[mid] * KT * r[:n, 9], en=c[:n, 5] > 0.5)


def inverse(rec, mid):
    i = dof[mid]
    tau = np.empty_like(rec["t"])
    for k in range(len(tau)):
        mujoco.mj_resetData(m, d)
        d.qpos[i], d.qvel[i], d.qacc[i] = rec["qs"][k], rec["qd"][k], rec["qdd"][k]
        mujoco.mj_inverse(m, d)
        tau[k] = d.qfrc_inverse[i]
    return tau


def forward(rec, mid, horizon):
    """Angle error at the end of each window when replaying the measured torque from the recorded start state."""
    i, a = dof[mid], act[mid]
    t, errs, traces = rec["t"], [], []
    starts = np.arange(t[np.argmax(rec["en"])] + 1.0, t[-1] - horizon, horizon)
    for t0 in starts:
        k0 = np.searchsorted(t, t0)
        if not rec["en"][k0:np.searchsorted(t, t0 + horizon)].all():
            continue
        mujoco.mj_resetData(m, d)
        d.qpos[i], d.qvel[i] = rec["qs"][k0], rec["qd"][k0]
        ts, qs = [], []
        while d.time < horizon:
            d.ctrl[a] = np.interp(t[k0] + d.time, t, rec["tau"])
            mujoco.mj_step(m, d)
            ts.append(t[k0] + d.time); qs.append(d.qpos[i])
        errs.append(np.degrees(qs[-1] - np.interp(ts[-1], t, rec["qs"])))
        traces.append((np.array(ts), np.array(qs)))
    return np.array(errs), traces


rows = []
fig, axes = plt.subplots(6, 2, figsize=(15, 16))
for row, path in zip(axes, sorted(glob.glob(f"{bench}/*.npz"))):
    name = os.path.basename(path)[:-4]
    for ax, mid in zip(row, "12"):
        rec = load(path, mid)
        tau_mj = inverse(rec, mid)
        ok = rec["en"]
        r2 = 1 - np.var(rec["tau"][ok] - tau_mj[ok]) / np.var(rec["tau"][ok])
        fwd = {h: forward(rec, mid, h) for h in HORIZONS}
        swing = np.degrees(np.ptp(rec["q"][ok]))
        rows.append((name, mid, r2, *[np.median(np.abs(fwd[h][0])) for h in HORIZONS], swing))
        a0 = np.argmax(ok); w = (rec["t"] > rec["t"][a0] + 3) & (rec["t"] < rec["t"][a0] + 7)
        ax.plot(rec["t"][w], np.degrees(rec["q"][w]), "k", lw=1.4, label="recorded angle")
        for k, (ts, qs) in enumerate(fwd[0.5][1]):
            if rec["t"][w][0] <= ts[0] <= rec["t"][w][-1]:
                ax.plot(ts, np.degrees(qs), "C1", lw=1.2, label="MuJoCo, driven by measured torque" if k == 0 or not ax.get_legend_handles_labels()[1][1:] else None)
        ax2 = ax.twinx()
        ax2.plot(rec["t"][w], rec["tau"][w], color="0.6", lw=0.6, label="measured torque")
        ax2.plot(rec["t"][w], tau_mj[w], color="C0", lw=1, label="MuJoCo inverse torque")
        ax2.set_ylabel("Nm", fontsize=7); ax2.tick_params(labelsize=6)
        ax.set_title(f"{name} id{mid}: torque R2 {r2:.2f}, 0.5 s angle err {rows[-1][4]:.1f} deg", fontsize=8)
        ax.set_ylabel("deg", fontsize=7); ax.tick_params(labelsize=6)
        if row is axes[0] and mid == "1":
            ax.legend(fontsize=6, loc="upper left"); ax2.legend(fontsize=6, loc="lower right")
fig.tight_layout(); fig.savefig(out, dpi=95)

print(f"{'trial':16s}{'motor':>6s}{'torque R2':>11s}{'|angle err| 0.25s':>19s}{'0.5s':>8s}{'swing':>9s}")
for name, mid, r2, e1, e2, swing in rows:
    print(f"{name:16s}{'id' + mid:>6s}{r2:11.2f}{e1:16.1f} deg{e2:5.1f} deg{swing:6.0f} deg")
print("saved", out)
