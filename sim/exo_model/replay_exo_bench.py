"""Run the MuJoCo exo arm with the copied controller and compare it with a real bench trial.

Usage:  python replay_exo_bench.py MODEL.xml USB_LOG.csv OUT.png [--motor 2] [--torque-scale 1.0] [--vel-tresh 10]

USB_LOG.csv comes from usb_logger.py. The trial's settings (K, B, dt, the Extension/Flexion targets, the starting state)
are read from the log. The simulated arm starts at the recorded angle at the moment the controller was enabled and then
runs closed-loop on its own for the whole trial, so it is compared only through what the controller does with it.
"""

import argparse

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
import pandas as pd

from exo_controller import ExoController

p = argparse.ArgumentParser()
p.add_argument("model"); p.add_argument("log"); p.add_argument("out")
p.add_argument("--motor", default="2")
p.add_argument("--torque-scale", type=float, default=1.0)
p.add_argument("--vel-tresh", type=float, default=10.0)
args = p.parse_args()

log = pd.read_csv(args.log)
run = log[log.run == 1].reset_index(drop=True)
t_log = (run.board_ms - run.board_ms[0]).values / 1000
q_ext = run.q_des[run.state == 0].iloc[0]
q_flex = run.q_des[run.state == 1].iloc[0]
# The first sample can still hold the previous trial's gains, so use the setting that holds for most of the trial.
K, B, dt = run.groupby(["K", "B", "dt"]).size().idxmax()
ctrl = ExoController(q_ext, q_flex, K, B, dt, vel_tresh=args.vel_tresh, start_state=int(run.state[0]),
                     torque_scale=args.torque_scale)

m = mujoco.MjModel.from_xml_path(args.model)
d = mujoco.MjData(m)
jnt = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"hip_id{args.motor}")
i, a = m.jnt_qposadr[jnt], mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"motor_id{args.motor}")
d.qpos[i] = np.radians(run.pos[0])
ctrl.start(0.0, run.pos[0])

sim = {k: [] for k in ("t", "q", "q_ref", "tau", "state")}
while d.time < t_log[-1]:
    q, qd = np.degrees(d.qpos[i]), np.degrees(d.qvel[i])
    d.ctrl[a] = ctrl.step(d.time, q, qd)
    for k, v in zip(sim, (d.time, q, ctrl.q_ref, d.ctrl[a], ctrl.state)):
        sim[k].append(v)
    mujoco.mj_step(m, d)
sim = {k: np.array(v) for k, v in sim.items()}


def periods(t, state):
    """Time between successive entries into Flexion."""
    up = t[1:][np.diff(state) > 0]
    return np.diff(up)


def amplitude(t, q, state):
    """Mean peak-to-peak angle per cycle."""
    up = t[1:][np.diff(state) > 0]
    return np.mean([np.ptp(q[(t >= u0) & (t < u1)]) for u0, u1 in zip(up[:-1], up[1:])])


P_real, P_sim = periods(t_log, run.state.values), periods(sim["t"], sim["state"])
A_real, A_sim = amplitude(t_log, run.pos.values, run.state.values), amplitude(sim["t"], sim["q"], sim["state"])
print(f"settings: K={K} B={B} dt={dt} targets {q_ext:g}/{q_flex:g} deg, start state {int(run.state[0])}, "
      f"vel_tresh {args.vel_tresh}, torque scale {args.torque_scale}")
print(f"cycle period   real {np.median(P_real):.3f} s   sim {np.median(P_sim):.3f} s   ({len(P_real)} / {len(P_sim)} cycles)")
print(f"angle swing    real {A_real:.1f} deg   sim {A_sim:.1f} deg")
print(f"angle range    real {run.pos.min():.1f}..{run.pos.max():.1f}   sim {sim['q'].min():.1f}..{sim['q'].max():.1f} deg")
print(f"torque range   real {run.tau_des.min():.2f}..{run.tau_des.max():.2f}   sim {sim['tau'].min():.2f}..{sim['tau'].max():.2f} Nm")

# Line one cycle up per trace: the period differs slightly, so overlay by time since entering Flexion.
fig, ax = plt.subplots(3, 1, figsize=(12, 10))
w = 8.0
ax[0].plot(t_log, run.pos, "k", lw=1.4, label="real angle")
ax[0].plot(t_log, run.theta_des, "k--", lw=0.9, label="real target")
ax[0].plot(sim["t"], sim["q"], "C1", lw=1.4, label="sim angle")
ax[0].plot(sim["t"], sim["q_ref"], "C1--", lw=0.9, label="sim target")
ax[0].set_xlim(0, w); ax[0].set_ylabel("deg"); ax[0].legend(fontsize=8, ncol=4)
ax[0].set_title(f"id{args.motor} bench, K={K} B={B} dt={dt}: first {w:g} s (closed loop, no resync)")
ax[1].plot(t_log, run.tau_des, "k", lw=1, label="real commanded torque")
ax[1].plot(sim["t"], sim["tau"], "C1", lw=1, label="sim torque")
ax[1].set_xlim(0, w); ax[1].set_ylabel("Nm"); ax[1].legend(fontsize=8)
for t, q, tau, st, c, lab in ((t_log, run.pos.values, run.tau_des.values, run.state.values, "k", "real"),
                             (sim["t"], sim["q"], sim["tau"], sim["state"], "C1", "sim")):
    up = t[1:][np.diff(st) > 0]
    for k, u in enumerate(up[1:-1]):
        sel = (t >= u) & (t < u + np.median(P_real) * 1.2)
        ax[2].plot(t[sel] - u, q[sel], c, lw=0.6, alpha=0.4, label=f"{lab}, every cycle" if k == 0 else None)
ax[2].set_xlabel("time since entering Flexion (s)"); ax[2].set_ylabel("deg"); ax[2].legend(fontsize=8)
ax[2].set_title(f"all cycles overlaid: period real {np.median(P_real):.2f} s, sim {np.median(P_sim):.2f} s")
fig.tight_layout(); fig.savefig(args.out, dpi=100)
print("saved", args.out)
