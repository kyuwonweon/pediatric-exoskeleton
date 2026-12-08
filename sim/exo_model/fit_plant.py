"""Fit each exo arm's dynamics (inertia, friction, damping, gravity) from usb_logger.py bench logs.

Usage:  python fit_plant.py OUT.npz LOG.csv [LOG.csv ...] [--base plant_params.npz]

The torque the motor delivers is Kt x current (signed per motor). For every logged sample it must equal
    tau = J qdd + Fc sign(qd) + Fv qd + Gc cos q + Gs sin q          (q in rad; Gc cos q + Gs sin q = A cos(q - q_peak))
which is linear in theta = [J, Fc, Fv, Gc, Gs]. Stacking one row per sample gives Phi theta = tau, solved by least squares
(minimum of |Phi theta - tau|^2). q comes from the encoder; qd and qdd are Savitzky-Golay derivatives of it.
sign(qd) is smoothed with tanh so that samples near standstill do not flip between +Fc and -Fc on encoder noise.

Also reports delivered / commanded torque per motor (Kt I vs the drive's tau_des), which exo_controller.ExoController
takes as torque_scale, and the leave-one-trial-out fit quality, so a parameter set that only fits its own data shows up.
Logs are grouped by motor from the id1/id2 in their file names. OUT.npz keeps any other keys from --base.
"""

import argparse
import os
import re

import numpy as np
import pandas as pd
from scipy.signal import savgol_filter

KT = 1.04                       # Nm/A at the joint: 0.13 Nm/A x 8:1 gear
CURRENT_SIGN = {"1": 1.0, "2": -1.0}  # confirmed by the 2026-10-23 friction sign test and the 2026-10-26 logs
FS = 50.0
V_SMOOTH = 0.05                 # rad/s, width of the tanh used for sign(qd)

p = argparse.ArgumentParser()
p.add_argument("out")
p.add_argument("logs", nargs="+")
p.add_argument("--base", default=None, help="npz whose other keys are copied into OUT")
args = p.parse_args()


def load(path, mid):
    d = pd.read_csv(path)
    q = np.radians(d.pos.values)
    qd = savgol_filter(q, 9, 3, deriv=1, delta=1 / FS)
    qdd = savgol_filter(q, 15, 3, deriv=2, delta=1 / FS)
    tau = savgol_filter(CURRENT_SIGN[mid] * KT * d.current.values, 9, 3)
    cmd = savgol_filter(d.tau_des.values, 9, 3)
    # drop the filter edges and any gap in the log (board stalls), where the derivatives are meaningless
    ok = np.ones(len(d), bool); ok[:8] = ok[-8:] = False
    for k in np.where(np.diff(d.board_ms.values) > 1.5 * 1000 / FS)[0]:
        ok[max(0, k - 8):k + 9] = False
    return dict(q=q[ok], qd=qd[ok], qdd=qdd[ok], tau=tau[ok], cmd=cmd[ok], on=(d.run.values == 1)[ok])


def regressor(r):
    return np.c_[r["qdd"], np.tanh(r["qd"] / V_SMOOTH), r["qd"], np.cos(r["q"]), np.sin(r["q"])]


def r2(y, p):
    return 1 - np.var(y - p) / np.var(y)


out = dict(np.load(args.base)) if args.base else {}
for mid in "12":
    paths = [f for f in args.logs if re.search(rf"_id{mid}_", os.path.basename(f))]
    if not paths:
        continue
    recs = [load(f, mid) for f in paths]
    Phi = np.vstack([regressor(r) for r in recs])
    tau = np.concatenate([r["tau"] for r in recs])
    theta, *_ = np.linalg.lstsq(Phi, tau, rcond=None)
    J, Fc, Fv, Gc, Gs = theta
    on = np.concatenate([r["on"] for r in recs])
    scale = np.linalg.lstsq(np.concatenate([r["cmd"] for r in recs])[on, None], tau[on], rcond=None)[0][0]
    print(f"id{mid}: {len(paths)} trials, {len(tau)} samples, fit R2 {r2(tau, Phi @ theta):.3f}")
    print(f"  J {J:.4f} kg m^2   Fc {Fc:.3f} Nm   Fv {Fv:.4f} Nm s/rad   gravity A {np.hypot(Gc, Gs):.3f} Nm, "
          f"hangs at {np.degrees(np.arctan2(Gs, Gc)) - 90:.1f} deg   delivered/commanded {scale:.3f}")
    for k, (path, r) in enumerate(zip(paths, recs)):
        rest = [x for j, x in enumerate(recs) if j != k]
        th_k, *_ = np.linalg.lstsq(np.vstack([regressor(x) for x in rest]), np.concatenate([x["tau"] for x in rest]), rcond=None)
        print(f"  {os.path.basename(path):42s} R2 own fit {r2(r['tau'], regressor(r) @ theta):.3f}   "
              f"left out of fit {r2(r['tau'], regressor(r) @ th_k):.3f}")
    out[f"plant_id{mid}"] = theta
    out[f"torque_scale_id{mid}"] = np.array(scale)
np.savez(args.out, **out)
print("saved", args.out)
