"""Virtual bench: does the phase controller lower the HUMAN hip torque? (fixed kinematics)

Idea (like Franks et al. BioRob 2020): the person's hip motion is taken from the Reznick dataset
and NOT changed by the exo. Then
    exo torque on the person  tau_assist = tau_motor - tau_arm
        tau_motor : what the real controller commands (50 Hz, board lag), ZOH
        tau_arm   : what it costs to swing the exo arm itself along that motion
                    (MuJoCo mj_inverse on the fitted exo_bench.xml arm: inertia, armature,
                    damping, friction, gravity)
    human hip torque          M_human = M_bio - tau_assist      (M_bio = Reznick moment x mass)
    exo power on the person   P_exo   = tau_assist * hip velocity

Controller = the real LegPipeline (frame -> phase portrait -> torque map -> safety), fed the
HIP angle (pelvis-relative, what the board encoder reads), at 50 Hz with 0.5 deg noise.

Conditions per subject and speed (level, leg 1 strides, left-leg pipeline + id1 arm):
    off      : motor 0 Nm (transparent) -> shows what the arm alone costs the person
    0p5      : peak 0.5 Nm  (what was bench-tested)
    2p0      : peak 2.0 Nm
    ideal2p0 : torque map at the TRUE phase, 2 Nm, no lag (best this torque shape can do)

Run:  ~/venvs/exo_sim/bin/python virtual_bench.py [--kc PATH_TO_kinematic_control] [--plot AB05]
"""
import argparse
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]                       # repository root
REZNICK = Path(os.environ.get("REZNICK_MAT", ROOT / "data/reznick/Normalized.mat"))
EXO_XML = ROOT / "sim/exo_model/exo_bench.xml"
MASS = np.load(HERE / "reznick_grf.npz")["mass"]          # AB01..AB10, kg
SUBJECTS = [f"AB{i:02d}" for i in range(1, 11)]
SPEEDS = {"s0x8": 0.8, "s1": 1.0, "s1x2": 1.2}

FS = 1000.0            # inverse-dynamics rate (Hz)
CTRL_DT = 0.02         # board rate
LAG_S = 0.07           # measured commanded -> applied lag on the bench (60-80 ms)
N_STRIDES = 20         # strides glued together per walk
SKIP_S = 6.0           # ignore warm-up + 2 s soft start
NOISE_DEG = 0.5


# ---- Data ---------------------------------------------------------------------------------------
def load_trial(f, subject, speed_key):
    """Leg-1 level strides in recorded order: hip angle (deg), moment (Nm/kg), stride time (s)."""
    t = f[f"Normalized/{subject}/Walk/{speed_key}/i0"]
    hip = t["jointAngles/HipAngles"][:, 0, :]
    mom = t["jointMoments/HipMoment"][:, 0, :]
    det = t["events/StrideDetails"][()]
    leg, T = det[3].astype(int), det[2] / 100.0
    ok = (leg == 1) & np.isfinite(hip).all(1) & np.isfinite(mom).all(1)
    return hip[ok], mom[ok], T[ok]


def glue(hip, mom, T, n=N_STRIDES):
    """Concatenate strides into one walk at FS; returns t, angle(deg), moment(Nm/kg), true phase."""
    n = min(n, len(T))
    angs, moms, phs = [], [], []
    for k in range(n):
        m = int(round(T[k] * FS))
        p = np.arange(m) / m
        x = np.linspace(0, 1, hip.shape[1])
        angs.append(np.interp(p, x, hip[k]))
        moms.append(np.interp(p, x, mom[k]))
        phs.append(p)
    a, mo, ph = map(np.concatenate, (angs, moms, phs))
    return np.arange(len(a)) / FS, a, mo, ph


def smooth_derivs(angle_deg):
    """Low-pass 8 Hz (removes stride-joint kinks), then velocity/acceleration in rad."""
    from scipy.signal import butter, filtfilt
    b, a = butter(2, 8 / (FS / 2))
    q = np.deg2rad(filtfilt(b, a, angle_deg))
    qd = np.gradient(q, 1 / FS)
    qdd = np.gradient(qd, 1 / FS)
    return q, qd, qdd


# ---- Exo arm (MuJoCo) ---------------------------------------------------------------------------
def arm_torque(q, qd, qdd):
    """Torque the motor needs just to move the id1 arm along q (worn: arm hangs down at q=0)."""
    import mujoco
    m = mujoco.MjModel.from_xml_path(str(EXO_XML))
    d = mujoco.MjData(m)
    # The bench xml is in bench orientation. Worn, the arm COM hangs straight down at hip 0,
    # so point gravity along the arm COM direction at q=0 (restoring both ways).
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "arm_id1")
    com = m.body_ipos[bid].copy()
    com[1] = 0.0
    m.opt.gravity[:] = 9.81 * com / np.linalg.norm(com)
    j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "hip_id1")
    dof = m.jnt_dofadr[j]
    out = np.empty(len(q))
    for k in range(len(q)):
        d.qpos[:] = 0
        d.qvel[:] = 0
        d.qacc[:] = 0
        d.qpos[m.jnt_qposadr[j]] = q[k]
        d.qvel[dof] = qd[k]
        d.qacc[dof] = qdd[k]
        mujoco.mj_inverse(m, d)
        out[k] = d.qfrc_inverse[dof]
    # parts, for the explanation (friction as Coulomb on velocity sign)
    I = m.body_mass[bid] * np.sum(com ** 2) + m.dof_armature[dof] + m.body_inertia[bid][1]
    parts = {"inertia": I * qdd, "damping": m.dof_damping[dof] * qd,
             "friction": m.dof_frictionloss[dof] * np.tanh(qd / 0.05),
             "gravity": m.body_mass[bid] * 9.81 * np.linalg.norm(com) * np.sin(q)}
    return out, parts


# ---- Controller ---------------------------------------------------------------------------------
def run_controller(angle_deg, peak, kc):
    """Real LegPipeline at 50 Hz on the (noisy) hip angle; returns applied torque at FS."""
    LegPipeline, TorqueMap, load_lookup = kc
    tmap = TorqueMap.load(peak_Nm=peak)
    pipe = LegPipeline("left", tmap, load_lookup())
    step = int(round(CTRL_DT * FS))
    idx = np.arange(0, len(angle_deg), step)
    rng = np.random.default_rng(0)
    a50 = angle_deg[idx] + rng.normal(0, NOISE_DEG, len(idx))
    v50 = np.gradient(a50, CTRL_DT)
    safe = np.empty(len(idx))
    fault = False
    for i, k in enumerate(idx):
        row = pipe.step(k / FS, a50[i], v50[i])
        safe[i] = row[5]
        fault |= bool(row[6])
    tau = np.repeat(safe, step)[:len(angle_deg)]                       # zero-order hold
    lag = int(round(LAG_S * FS))
    tau = np.concatenate([np.zeros(lag), tau[:-lag]])                   # board lag
    return tau, fault


def ideal_torque(phase, peak, kc):
    TorqueMap = kc[1]
    tmap = TorqueMap.load(peak_Nm=peak)
    return np.array([tmap.command(p, 0.0, 1.25, 0.0) for p in phase])


# ---- Metrics ------------------------------------------------------------------------------------
def metrics(M_bio, tau_assist, qd, phase, keep):
    M_h = M_bio - tau_assist
    n_str = max(1, np.sum(np.diff(phase[keep]) < -0.5))
    dt = 1 / FS
    P_exo = tau_assist * qd
    P_bio, P_h = M_bio * qd, M_h * qd
    sig = np.abs(M_bio) > 0.1 * np.abs(M_bio[keep]).max()
    agree = np.sign(tau_assist) == np.sign(M_bio)
    w = np.abs(tau_assist) * sig
    return {
        "exo_pos_J": np.sum(np.clip(P_exo[keep], 0, None)) * dt / n_str,
        "exo_neg_J": np.sum(np.clip(P_exo[keep], None, 0)) * dt / n_str,
        "bio_pos_J": np.sum(np.clip(P_bio[keep], 0, None)) * dt / n_str,
        "human_pos_J": np.sum(np.clip(P_h[keep], 0, None)) * dt / n_str,
        "pos_work_change_%": 100 * (np.sum(np.clip(P_h[keep], 0, None))
                                    / np.sum(np.clip(P_bio[keep], 0, None)) - 1),
        "rms_moment_change_%": 100 * (np.sqrt(np.mean(M_h[keep] ** 2))
                                      / np.sqrt(np.mean(M_bio[keep] ** 2)) - 1),
        "same_sign_as_bio_%": 100 * np.sum((w * agree)[keep]) / max(np.sum(w[keep]), 1e-9),
        "exo_power_pos_%": 100 * np.mean(P_exo[keep][np.abs(tau_assist[keep]) > 0.02] > 0),
    }


def phase_avg(x, phase, keep, nb=50):
    b = np.minimum((phase[keep] * nb).astype(int), nb - 1)
    return np.array([np.mean(x[keep][b == i]) for i in range(nb)])


# ---- Main ---------------------------------------------------------------------------------------
def import_kc(path):
    sys.path.insert(0, str(path))
    from kinematic_control.ros.phase_controller_node import LegPipeline
    from kinematic_control.torque_map import TorqueMap
    from kinematic_control.estimation.phase_portrait.phase_portrait import load_lookup
    return LegPipeline, TorqueMap, load_lookup


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kc", default=str(ROOT / "kinematic_control"))
    ap.add_argument("--plot", default="AB05")
    ap.add_argument("--out", default=str(HERE / "results"))
    args = ap.parse_args()
    kc = import_kc(args.kc)
    out = Path(args.out)
    out.mkdir(exist_ok=True)

    import h5py
    rows, curves = [], {}
    with h5py.File(REZNICK, "r") as f:
        for si, subj in enumerate(SUBJECTS):
            for sk, v in SPEEDS.items():
                try:
                    hip, mom, T = load_trial(f, subj, sk)
                except KeyError:
                    continue
                if len(T) < 10:
                    print(f"{subj} {v}: only {len(T)} strides, skipped")
                    continue
                t, ang, mom_kg, ph = glue(hip, mom, T)
                q, qd, qdd = smooth_derivs(ang)
                tau_arm, parts = arm_torque(q, qd, qdd)
                M_bio = mom_kg * MASS[si]
                keep = t > SKIP_S
                conds = {"off": (np.zeros_like(t), False)}
                for peak in (0.5, 2.0):
                    conds[f"{peak:.1f}".replace(".", "p")] = run_controller(ang, peak, kc)
                conds["ideal2p0"] = (ideal_torque(ph, 2.0, kc), False)
                for name, (tau_m, fault) in conds.items():
                    ta = tau_m - tau_arm
                    m = metrics(M_bio, ta, qd, ph, keep)
                    m.update(subject=subj, speed=v, cond=name, fault=fault,
                             arm_rms_Nm=float(np.sqrt(np.mean(tau_arm[keep] ** 2))),
                             motor_peak_Nm=float(np.abs(tau_m[keep]).max()))
                    rows.append(m)
                    if subj == args.plot and v == 1.0:
                        curves[name] = dict(M_bio=phase_avg(M_bio, ph, keep),
                                            ta=phase_avg(ta, ph, keep),
                                            tm=phase_avg(tau_m, ph, keep),
                                            P=phase_avg(ta * qd, ph, keep))
                if subj == args.plot and v == 1.0:
                    curves["_parts"] = {k: phase_avg(p, ph, keep) for k, p in parts.items()}
                    curves["_arm"] = phase_avg(tau_arm, ph, keep)
                    curves["_q"] = phase_avg(np.rad2deg(q), ph, keep)
                print(f"{subj} {v} m/s done (arm rms {rows[-1]['arm_rms_Nm']:.2f} Nm,"
                      f" faults {[r['cond'] for r in rows[-4:] if r['fault']]})")

    np.save(out / "rows.npy", rows, allow_pickle=True)
    summarize(rows, out)
    if curves:
        plot(curves, args.plot, out)


def summarize(rows, out):
    keys = ["exo_pos_J", "exo_neg_J", "bio_pos_J", "human_pos_J", "pos_work_change_%",
            "rms_moment_change_%", "same_sign_as_bio_%", "exo_power_pos_%", "motor_peak_Nm"]
    lines = []
    for cond in ("off", "0p5", "2p0", "ideal2p0"):
        for v in (0.8, 1.0, 1.2, None):
            sel = [r for r in rows if r["cond"] == cond and (v is None or r["speed"] == v)]
            if not sel:
                continue
            nf = sum(r["fault"] for r in sel)
            s = f"{cond:9s} {'all' if v is None else v:>4} n={len(sel):2d} faults={nf} | " + \
                "  ".join(f"{k} {np.mean([r[k] for r in sel]):+.2f}" for k in keys)
            lines.append(s)
    txt = "\n".join(lines)
    print(txt)
    (out / "summary.txt").write_text(txt + "\n")


def plot(c, subj, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    x = np.linspace(0, 100, len(c["off"]["M_bio"]), endpoint=False)
    fig, ax = plt.subplots(2, 2, figsize=(13, 8))
    a = ax[0, 0]
    a.plot(x, c["off"]["M_bio"], "k", lw=2, label="biological (Reznick × mass)")
    a.plot(x, c["off"]["M_bio"] - c["2p0"]["ta"], "C2", label="human, exo 2 Nm")
    a.set_title(f"{subj} 1.0 m/s: hip moment (+ flexion)")
    a.set_ylabel("Nm")
    a.legend(fontsize=8)
    a = ax[0, 1]
    for name, col in (("off", "0.5"), ("0p5", "C0"), ("2p0", "C2"), ("ideal2p0", "C3")):
        a.plot(x, c[name]["ta"], color=col, label=name)
    a.axhline(0, color="0.7", lw=0.5)
    a.set_title("exo torque on the person = motor − arm")
    a.set_ylabel("Nm")
    a.legend(fontsize=8)
    a = ax[1, 0]
    for name, col in (("off", "0.5"), ("0p5", "C0"), ("2p0", "C2"), ("ideal2p0", "C3")):
        a.plot(x, c[name]["P"], color=col, label=name)
    a.axhline(0, color="0.7", lw=0.5)
    a.set_title("exo power on the person (+ = helping)")
    a.set_ylabel("W")
    a.set_xlabel("gait phase (%)")
    a.legend(fontsize=8)
    a = ax[1, 1]
    for k, p in c["_parts"].items():
        a.plot(x, p, label=k)
    a.plot(x, c["_arm"], "k", lw=2, label="mj_inverse total")
    a.set_title("cost of swinging the exo arm (motor off)")
    a.set_ylabel("Nm")
    a.set_xlabel("gait phase (%)")
    a.legend(fontsize=8)
    for a in ax.flat:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out / f"{subj}_1p0.png", dpi=110)
    print("saved", out / f"{subj}_1p0.png")


if __name__ == "__main__":
    main()
