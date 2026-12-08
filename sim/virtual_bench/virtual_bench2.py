"""Virtual bench, round 2: arm cancellation + later torque timing (sim-only controller variants).

Same fixed-kinematics bench as virtual_bench.py. The controller is LegPipeline's chain rebuilt here
so two things can be added before Safety:

  1. timing shift : assist = TorqueMap(phase - shift)                 (shift in fraction of stride)
  2. arm map      : + expected arm torque at (phase + rate*lead), from the AVERAGE hip trajectory of
                    the other 9 people (leave-one-out), scaled with the live stride time:
                       q(phi) avg, qd = q'(phi)*rate, qdd = q''(phi)*rate^2
                       tau_arm = I*qdd + b*qd + fc*tanh(qd/0.05) + m g r sin(q_measured)
                    lead covers ZOH + board lag. rate = smoothed d(phase)/dt from the estimator.

Safety is the real Safety class; only its cap and rate limit are set per run (reported).

Run:  ~/venvs/exo_sim/bin/python virtual_bench2.py --kc PATH_TO_kinematic_control
"""
import argparse
from pathlib import Path

import numpy as np

import virtual_bench as vb

HERE = Path(__file__).resolve().parent
LEAD_S = vb.LAG_S + vb.CTRL_DT          # board lag + one tick of hold


def arm_params():
    import mujoco
    m = mujoco.MjModel.from_xml_path(str(vb.EXO_XML))
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "arm_id1")
    dof = m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "hip_id1")]
    com = m.body_ipos[bid].copy()
    com[1] = 0
    r = np.linalg.norm(com)
    return dict(I=m.body_mass[bid] * r ** 2 + m.dof_armature[dof] + m.body_inertia[bid][1],
                b=m.dof_damping[dof], fc=m.dof_frictionloss[dof], mgr=m.body_mass[bid] * 9.81 * r)


class ArmMap:
    """Average normalized hip trajectory -> expected arm torque at any phase and stride rate."""

    def __init__(self, mean_hip_deg, p):
        n = len(mean_hip_deg)
        q = np.deg2rad(mean_hip_deg)
        # periodic derivatives w.r.t. phase via FFT (smooth, no edge effects); keep 8 harmonics
        F = np.fft.rfft(q)
        F[9:] = 0
        k = np.arange(len(F))
        self.q = np.fft.irfft(F, n)
        self.dq = np.fft.irfft(F * 2j * np.pi * k, n)
        self.ddq = np.fft.irfft(F * (2j * np.pi * k) ** 2, n)
        self.n, self.p = n, p

    def torque(self, phase, rate, q_meas_deg):
        i = int((phase % 1.0) * self.n) % self.n
        qd, qdd = self.dq[i] * rate, self.ddq[i] * rate ** 2
        p = self.p
        return (p["I"] * qdd + p["b"] * qd + p["fc"] * np.tanh(qd / 0.05)
                + p["mgr"] * np.sin(np.deg2rad(q_meas_deg)))


def run_variant(angle_deg, kc_mods, peak, shift, arm_map, cap, max_rate):
    PhasePortrait, TorqueMap, load_lookup, make_leg_safety = kc_mods
    tmap = TorqueMap.load(peak_Nm=peak)
    est = PhasePortrait(dt=vb.CTRL_DT, lookup=load_lookup())
    safety = make_leg_safety("left", vb.CTRL_DT, peak_Nm=peak)
    safety.limits.max_torque = cap
    safety.limits.max_rate = max_rate
    safety.enable()
    step = int(round(vb.CTRL_DT * vb.FS))
    idx = np.arange(0, len(angle_deg), step)
    rng = np.random.default_rng(0)
    a50 = angle_deg[idx] + rng.normal(0, vb.NOISE_DEG, len(idx))
    v50 = np.gradient(a50, vb.CTRL_DT)
    safe = np.empty(len(idx))
    rate, last_ph, fault = 0.9, None, False
    for i in range(len(idx)):
        ph = est.step(a50[i])
        if ph is not None and last_ph is not None:
            d = (ph - last_ph) % 1.0
            if d < 0.2:                                   # ignore wraps/jumps
                rate += (d / vb.CTRL_DT - rate) * (vb.CTRL_DT / 0.5)   # 0.5 s smoothing
        last_ph = ph
        rate = float(np.clip(rate, 0.4, 1.5))
        desired = 0.0
        if ph is not None:
            desired = tmap.command((ph - shift) % 1.0, 0.0, 1.25, 0.0)
            if arm_map is not None:
                desired += arm_map.torque(ph + rate * LEAD_S, rate, a50[i])
        safe[i] = safety.step(desired, est.walking, a50[i], v50[i])
        fault |= safety.fault is not None
    tau = np.repeat(safe, step)[:len(angle_deg)]
    lag = int(round(vb.LAG_S * vb.FS))
    return np.concatenate([np.zeros(lag), tau[:-lag]]), fault


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kc", default=str(vb.ROOT / "kinematic_control"))
    args = ap.parse_args()
    import sys
    sys.path.insert(0, args.kc)
    from kinematic_control.estimation.phase_portrait.phase_portrait import PhasePortrait, load_lookup
    from kinematic_control.torque_map import TorqueMap
    from kinematic_control.safety import make_leg_safety
    mods = (PhasePortrait, TorqueMap, load_lookup, make_leg_safety)
    p = arm_params()

    variants = {   # name: (peak, shift, arm comp?, cap, max_rate)
        "base 2Nm":             (2.0, 0.00, False, 2.0, 20.0),
        "shift5% 2Nm":          (2.0, 0.05, False, 2.0, 20.0),
        "shift10% 2Nm":         (2.0, 0.10, False, 2.0, 20.0),
        "shift15% 2Nm":         (2.0, 0.15, False, 2.0, 20.0),
        "arm 0.5Nm cap2":       (0.5, 0.00, True, 2.0, 60.0),
        "arm 2Nm cap2":         (2.0, 0.00, True, 2.0, 60.0),
        "arm 2Nm cap4":         (2.0, 0.00, True, 4.0, 60.0),
        "arm+shift10% 2Nm cap4": (2.0, 0.10, True, 4.0, 60.0),
        "arm only cap4":        (0.0, 0.00, True, 4.0, 60.0),
    }
    import h5py
    rows = []
    with h5py.File(vb.REZNICK, "r") as f:
        trials = {}
        for s in vb.SUBJECTS:
            for sk, v in vb.SPEEDS.items():
                try:
                    trials[(s, v)] = vb.load_trial(f, s, sk)
                except KeyError:
                    pass
    for si, s in enumerate(vb.SUBJECTS):
        others = np.concatenate([h for (o, v), (h, _, _) in trials.items() if o != s])
        amap = ArmMap(others.mean(0), p)
        for v in vb.SPEEDS.values():
            if (s, v) not in trials or len(trials[(s, v)][2]) < 10:
                continue
            hip, mom, T = trials[(s, v)]
            t, ang, mk, ph = vb.glue(hip, mom, T)
            q, qd, qdd = vb.smooth_derivs(ang)
            arm, _ = vb.arm_torque(q, qd, qdd)
            M = mk * vb.MASS[si]
            keep = t > vb.SKIP_S
            for name, (peak, shift, comp, cap, mr) in variants.items():
                tm, fault = run_variant(ang, mods, peak, shift, amap if comp else None, cap, mr)
                m = vb.metrics(M, tm - arm, qd, ph, keep)
                m.update(name=name, subject=s, speed=v, fault=fault,
                         motor_peak=float(np.abs(tm[keep]).max()),
                         arm_resid_rms=float(np.sqrt(np.mean((tm - arm)[keep] ** 2)))
                         if name == "arm only cap4" else np.nan)
                rows.append(m)
        print(s, "done")
    np.save(HERE / "results" / "rows2.npy", rows, allow_pickle=True)
    lines = [f"{'variant':24s} {'+work %':>8s} {'exo +J':>7s} {'exo -J':>7s} {'same sign %':>11s}"
             f" {'motor peak':>10s} faults"]
    for name in variants:
        sel = [r for r in rows if r["name"] == name]
        g = lambda k: np.mean([r[k] for r in sel])
        lines.append(f"{name:24s} {g('pos_work_change_%'):+8.2f} {g('exo_pos_J'):7.2f} "
                     f"{g('exo_neg_J'):7.2f} {g('same_sign_as_bio_%'):11.1f} "
                     f"{g('motor_peak'):10.2f} {sum(r['fault'] for r in sel)}")
    sel = [r for r in rows if r["name"] == "arm only cap4"]
    lines.append(f"arm-only: residual arm torque felt by person rms {np.mean([r['arm_resid_rms'] for r in sel]):.2f} Nm")
    txt = "\n".join(lines)
    print(txt)
    (HERE / "results" / "summary2.txt").write_text(txt + "\n")


if __name__ == "__main__":
    main()
