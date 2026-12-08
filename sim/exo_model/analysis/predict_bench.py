"""Predict bench trials before running them: period, angle range, peak torque and state times per setting.

Runs the closed-loop sim (exo_controller + MODEL) from the arm hanging at rest, N noise seeds per setting, and
reports the mean and spread over seeds. The board switches on a noisy speed, so exact switch times can't be
predicted; these numbers don't depend on them. The first SKIP seconds are dropped (start-up from rest).

Usage: python analysis/predict_bench.py [MODEL.xml] [--seeds 20] [--dur 60] [--out predictions.csv]
"""
import argparse, os, sys, numpy as np, pandas as pd, mujoco
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from exo_controller import ExoController

# (motor, K, B, dt). Fitted so far: K 0.1/0.5, B 0.01/0.03, dt 0.7/1.
SETTINGS = [(m, K, B, dt) for m in ("1", "2") for K, B, dt in (
    (0.3, 0.02, 1.0),   # in between the fitted settings
    (0.1, 0.01, 0.5),   # faster than anything fitted
    (0.5, 0.02, 0.7),   # fitted K and dt, new B
    (0.2, 0.03, 1.0),   # highest fitted B with a new K (B is capped at 0.03: 0.05 vibrated on the real bench)
    (1.0, 0.01, 1.0),   # stiffer than fitted
)]
TARGETS = {"1": (50.0, 110.0), "2": (30.0, 90.0)}  # ext/flex, as on the Oct 26 bench
SKIP = 5.0

ap = argparse.ArgumentParser()
ap.add_argument("model", nargs="?", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "exo_bench.xml"))
ap.add_argument("--seeds", type=int, default=20)
ap.add_argument("--dur", type=float, default=60.0)
ap.add_argument("--out", default="predictions_bench.csv")
args = ap.parse_args()
m = mujoco.MjModel.from_xml_path(args.model)


def hang_angle(d, adr, body):
    best = None
    for a in np.radians(np.arange(-90, 180, 0.25)):
        d.qpos[adr] = a; mujoco.mj_forward(m, d)
        if best is None or d.xipos[body][2] < best[0]: best = (d.xipos[body][2], a)
    return np.degrees(best[1])


def run(mid, K, B, dt, seed):
    d = mujoco.MjData(m)
    j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"hip_id{mid}"); i, body = m.jnt_qposadr[j], m.jnt_bodyid[j]
    a = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"motor_id{mid}")
    q0 = hang_angle(d, i, body); mujoco.mj_resetData(m, d); d.qpos[i] = np.radians(q0)
    c = ExoController(*TARGETS[mid], K, B, dt, start_state=1, seed=seed); c.start(0.0, q0)
    T, Q, U, S = [], [], [], []
    while d.time < args.dur:
        q, qd = np.degrees(d.qpos[i]), np.degrees(d.qvel[i]); d.ctrl[a] = c.step(d.time, q, qd)
        T.append(d.time); Q.append(q); U.append(d.ctrl[a]); S.append(c.state); mujoco.mj_step(m, d)
    T, Q, U, S = map(np.array, (T, Q, U, S)); w = T >= SKIP
    up = T[1:][(np.diff(S) > 0) & (T[1:] >= SKIP)]  # entries into Flexion
    per = np.diff(up)
    flex = np.mean(S[w] == 1)
    # per-cycle extremes, averaged over cycles
    cyc = [(Q[(T >= a0) & (T < a1)], U[(T >= a0) & (T < a1)]) for a0, a1 in zip(up[:-1], up[1:])]
    return dict(period=per.mean() if len(per) else np.nan, q_min=np.mean([c_[0].min() for c_ in cyc]),
                q_max=np.mean([c_[0].max() for c_ in cyc]), tau_min=np.mean([c_[1].min() for c_ in cyc]),
                tau_max=np.mean([c_[1].max() for c_ in cyc]), flex_frac=flex, start=q0)


rows = []
for mid, K, B, dt in SETTINGS:
    R = pd.DataFrame([run(mid, K, B, dt, s) for s in range(args.seeds)])
    row = dict(leg="left" if mid == "1" else "right", motor=f"id{mid}", K=K, B=B, dt=dt,
               q_ext=TARGETS[mid][0], q_flex=TARGETS[mid][1], start_deg=R.start[0])
    for k in ("period", "q_min", "q_max", "tau_min", "tau_max", "flex_frac"):
        row[k] = R[k].mean(); row[k + "_sd"] = R[k].std()
    rows.append(row)
    print(f"id{mid} K={K:<4} B={B:<5} dt={dt:<4} period {row['period']:.2f}±{row['period_sd']:.2f} s   "
          f"angle {row['q_min']:5.1f}..{row['q_max']:5.1f} deg   torque {row['tau_min']:+.2f}..{row['tau_max']:+.2f} Nm   "
          f"flexion {100 * row['flex_frac']:.0f}% of cycle", flush=True)
pd.DataFrame(rows).to_csv(args.out, index=False)
print("wrote", args.out)
