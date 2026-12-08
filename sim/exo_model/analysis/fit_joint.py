"""Fit one motor arm's plant from the real logs and write it into a plant-params file for build_exo_bench.py.

Steps:
  1. drive inertia c: in the K=B=0 logs (swing, transparency) the commanded torque is 0, but the motor still gives
     about -c qdd. Least squares of Kt*I on qdd, qd, sign(qd) and a constant, at the best 0-3 sample lag.
  2. plant: output-error fit to the free swings (K=B=0) and re-synced Oct 26 bench segments together. It matches
     the angle only (no current), so it does not depend on the current-to-torque factor. Parameters: hanging angle,
     gravity amplitude, Coulomb and viscous friction and total armature. The start point is the arm in --model.
     The drive's delivered/commanded torque (gear) is held at --gear: scaling gear, gravity, friction and inertia all
     by one factor gives exactly the same motion, so the angle cannot pin the overall scale (a free gear wandered to
     18.8 with everything else x20 at the same error).
  3. write: converts the fit to the builder's format (J, Fc, Fv, Gc, Gs, with tau = J qdd + Fc sign(qd) + Fv qd +
     Gc cos q + Gs sin q, J = armature - c + m r^2) plus torque_scale_idN and drive_inertia_idN. The other motor's
     entries are copied from --params-in.

Usage: python analysis/fit_joint.py MOTOR SWING_CSV [ZERO_CMD_CSV ...] [--params-in P.npz] [--params-out P.npz]
Then:  python build_exo_bench.py P.npz exo_bench.xml
Run it from exo_mujoco/. Takes about 6 min per motor.
"""
import argparse, glob, time, numpy as np, pandas as pd, mujoco
from scipy.signal import savgol_filter
from scipy.optimize import minimize

KT = 1.04                    # Nm/A at the joint (AKE60-8: 0.13 Nm/A x 8)
CURRENT_SIGN = {"1": 1, "2": -1}  # joint torque = sign * KT * current (2026-10-23 bench)
G = 9.81

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("motor", choices=["1", "2"])
ap.add_argument("swing", help="K=B=0 free-swing USB log")
ap.add_argument("zero_cmd", nargs="*", help="more K=B=0 logs for the drive inertia (default: the swing log plus "
                                            "usb_logs/*_idN_transparency.csv)")
ap.add_argument("--bench", default="usb_logs/20261026-*_id{m}_*.csv", help="bench logs glob, {m} = motor")
ap.add_argument("--model", default="exo_bench.xml", help="start point")
ap.add_argument("--params-in", default="plant_params_20261028.npz")
ap.add_argument("--params-out", default="plant_params_20261028.npz")
ap.add_argument("--maxiter", type=int, default=400)
ap.add_argument("--gear", type=float, default=1.0, help="delivered/commanded torque, held fixed")
args = ap.parse_args()
MID = args.motor

# ---- 1. drive inertia from the zero-command logs
zero_logs = [args.swing] + (args.zero_cmd or sorted(glob.glob(f"usb_logs/*_id{MID}_transparency.csv")))
cs = []
for f in zero_logs:
    z = pd.read_csv(f); dt = np.median(np.diff(z.host_time.values)); q = np.radians(z.pos.values)
    qd, qdd = savgol_filter(q, 11, 3, deriv=1, delta=dt), savgol_filter(q, 11, 3, deriv=2, delta=dt)
    tau = CURRENT_SIGN[MID] * KT * z.current.values
    best = None
    for lag in range(4):  # the drive's current responds a sample or two after the acceleration
        y = tau[lag:]; n = len(y)
        X = np.c_[qdd[:n], qd[:n], np.tanh(qd[:n] / 0.2), np.ones(n)]
        c, *_ = np.linalg.lstsq(X, y, rcond=None); r2 = 1 - np.var(y - X @ c) / np.var(y)
        if best is None or r2 > best[0]: best = (r2, lag, -c[0])
    print(f"drive inertia {best[2]:.4f} kg m2 (R2 {best[0]:.2f}, lag {best[1]})  {f}")
    cs.append(best[2])
c_drive = float(np.mean(cs))
print(f"drive inertia used: {c_drive:.4f} kg m2")

# ---- 2. plant fit
m = mujoco.MjModel.from_xml_path(args.model); dd = mujoco.MjData(m)
j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"hip_id{MID}"); dof, adr, body = m.jnt_dofadr[j], m.jnt_qposadr[j], m.jnt_bodyid[j]
act = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"motor_id{MID}")
r = np.linalg.norm(m.body_ipos[body])

# free swings: from motion onset after each release, 1.4 s
d = pd.read_csv(args.swing); t = (d.host_time - d.host_time.iloc[0]).values; q = d.pos.values
v = savgol_filter(q, 9, 3, deriv=1, delta=0.02)
rest = np.median(q[np.abs(v) < 2])
swings = []
for i in range(1, len(q) - 5):
    if abs(q[i] - rest) > 20 and abs(v[i]) < 3 and abs(v[i + 1]) >= 3 and abs(q[i + 5] - q[i]) > 1 and np.sign(q[i + 5] - q[i]) == np.sign(rest - q[i]):
        if swings and t[i] - swings[-1][0] < 0.8: continue
        w = (t >= t[i]) & (t <= t[i] + 1.4); swings.append((t[i], q[i], t[w] - t[i], q[w]))
# bench: every 4th state segment of each trial, re-synced to the measured angle and speed
bench = []
for f in sorted(glob.glob(args.bench.format(m=MID))):
    b = pd.read_csv(f); b = b[b.run == 1].reset_index(drop=True); tb = (b.board_ms - b.board_ms[0]).values / 1000
    K, B, _ = b.groupby(["K", "B", "dt"]).size().idxmax(); qb = b.pos.values; vb = savgol_filter(qb, 9, 3, deriv=1, delta=0.02)
    sw = np.flatnonzero(np.diff(b.state.values) != 0) + 1
    for s, e in list(zip(sw[:-1], sw[1:]))[::4]:
        bench.append((K, B, qb[s], vb[s], tb[s:e] - tb[s], b.theta_des.values[s:e], qb[s:e]))
print(f"{len(swings)} swings, {len(bench)} bench segments, arm r={r:.3f}")

def set_params(p):
    hang, A, Fc, Fv, arm = p
    th = np.radians(hang) - np.pi / 2  # COM direction in the body frame; the arm hangs at th + 90 deg (build_exo_bench.py)
    m.body_ipos[body] = (r * np.cos(th), 0, r * np.sin(th)); m.body_mass[body] = A / (G * r)
    m.dof_frictionloss[dof], m.dof_damping[dof], m.dof_armature[dof], m.actuator_gear[act, 0] = Fc, Fv, arm, args.gear

def run(q0, v0, tt, ctrl=None):
    mujoco.mj_resetData(m, dd); dd.qpos[adr] = np.radians(q0); dd.qvel[dof] = np.radians(v0)
    out = np.empty(len(tt)); k = 0
    while k < len(tt):
        while dd.time < tt[k]:
            if ctrl: dd.ctrl[act] = ctrl(dd.time, np.degrees(dd.qpos[adr]), np.degrees(dd.qvel[dof]))
            mujoco.mj_step(m, dd)
        out[k] = np.degrees(dd.qpos[adr]); k += 1
    return out

def errors(p):
    set_params(p)
    es = [np.sqrt(np.mean((run(q0, 0, tt) - qr) ** 2)) for _, q0, tt, qr in swings]
    eb = [np.sqrt(np.mean((run(q0, v0, tt, lambda tm, qq, vv: K * (np.interp(tm, tt, ref) - qq) - B * vv) - qr) ** 2))
          for K, B, q0, v0, tt, ref, qr in bench]
    return np.array(es), np.array(eb)

th0 = np.arctan2(m.body_ipos[body][2], m.body_ipos[body][0])
s0 = args.gear / m.actuator_gear[act, 0]  # restate the start point at the fixed gear (same motion)
p0 = np.array([np.degrees(th0) + 90, m.body_mass[body] * G * r * s0, m.dof_frictionloss[dof] * s0,
               m.dof_damping[dof] * s0, m.dof_armature[dof] * s0])
es, eb = errors(p0)
print("start  ", np.round(p0, 4), f" swing {es.mean():.2f}  bench {eb.mean():.2f} deg")
scale = p0.copy(); scale[0] = 1
cost = lambda x: (lambda e: e[0].mean() + e[1].mean())(errors(x * scale)) if np.all(x[1:] > 0.05) else 1e3
t0 = time.time()
res = minimize(cost, p0 / scale, method="Nelder-Mead", options=dict(maxiter=args.maxiter, xatol=1e-3, fatol=0.01))
p = res.x * scale; es, eb = errors(p)
hang, A, Fc, Fv, arm = p; gear = args.gear
print(f"fit ({time.time() - t0:.0f} s): swing {es.mean():.2f}  bench {eb.mean():.2f} deg")
print(f"  hang {hang:.1f} deg  gravity {A:.3f} Nm  Coulomb {Fc:.3f} Nm  viscous {Fv:.4f} Nm s/rad  "
      f"armature {arm:.4f} kg m2 (drive {c_drive:.4f})  gear {gear:.3f}")

# ---- 3. write the params file
P = dict(np.load(args.params_in))
q_peak = np.radians(hang + 90)  # holding against gravity costs the most here (arm horizontal)
P[f"plant_id{MID}"] = np.array([arm - c_drive + A * r / G + 1e-5, Fc, Fv, A * np.cos(q_peak), A * np.sin(q_peak)])
P[f"torque_scale_id{MID}"] = np.array(gear)
P[f"drive_inertia_id{MID}"] = np.array(c_drive)
P[f"fit_note_id{MID}"] = np.array(f"analysis/fit_joint.py {time.strftime('%Y-%m-%d')}: {args.swing} + {args.bench.format(m=MID)}; "
                                  f"swing {es.mean():.2f} bench {eb.mean():.2f} deg")
np.savez(args.params_out, **P)
print("wrote", args.params_out)
