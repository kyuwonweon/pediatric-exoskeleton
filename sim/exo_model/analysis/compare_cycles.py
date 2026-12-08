import os
"""Phase-averaged torque per cycle: real (filtered tau_des) vs sim, for each USB log."""
import glob, os, sys, numpy as np, pandas as pd, mujoco
from scipy.signal import savgol_filter
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from exo_controller import ExoController
m = mujoco.MjModel.from_xml_path(sys.argv[1])

def cycles(t, st, y, n=100):
    up = t[1:][np.diff(st) > 0]; out = []
    for a, b in zip(up[:-1], up[1:]):
        s = (t >= a) & (t < b)
        out.append(np.interp(np.linspace(0, 1, n), (t[s] - a) / (b - a), y[s]))
    return np.mean(out, axis=0)

for f in sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "usb_logs", "*.csv"))):
    name = os.path.basename(f)[16:-4]; mid = name[2]
    run = pd.read_csv(f); run = run[run.run == 1].reset_index(drop=True)
    if run.empty or (run.K == 0).all(): continue  # controller off or K=B=0 (swing / transparency logs)
    t =(run.board_ms - run.board_ms[0]).values / 1000
    K, B, dt = run.groupby(["K", "B", "dt"]).size().idxmax()
    c = ExoController(run.q_des[run.state == 0].iloc[0], run.q_des[run.state == 1].iloc[0], K, B, dt, start_state=int(run.state[0]))
    d = mujoco.MjData(m); i = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"hip_id{mid}")]
    a = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"motor_id{mid}")
    d.qpos[i] = np.radians(run.pos[0]); c.start(0.0, run.pos[0]); S = []
    while d.time < t[-1]:
        q, qd = np.degrees(d.qpos[i]), np.degrees(d.qvel[i]); d.ctrl[a] = c.step(d.time, q, qd)
        S.append((d.time, c.state, d.ctrl[a], q)); mujoco.mj_step(m, d)
    S = np.array(S)
    real = cycles(t, run.state.values, savgol_filter(run.tau_des.values, 9, 3))
    sim = cycles(S[:, 0], S[:, 1], S[:, 2])
    rq = cycles(t, run.state.values, run.pos.values); sq = cycles(S[:, 0], S[:, 1], S[:, 3])
    up = lambda tt, ss: np.median(np.diff(tt[1:][np.diff(ss) > 0]))
    print(f"period real {up(t, run.state.values):.2f} sim {up(S[:, 0], S[:, 1]):.2f}  ", end="")
    print(f"{name:18s} K={K} B={B} dt={dt}  torque real {real.min():+.2f}..{real.max():+.2f}  sim {sim.min():+.2f}..{sim.max():+.2f}  "
          f"rmse {np.sqrt(np.mean((real - sim)**2)):.2f} Nm  r {np.corrcoef(real, sim)[0, 1]:.2f}  | angle rmse {np.sqrt(np.mean((rq - sq)**2)):.1f} deg")
