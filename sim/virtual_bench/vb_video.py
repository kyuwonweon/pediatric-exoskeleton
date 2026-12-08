"""Virtual-bench video: one recorded walker (Reznick), the real controller code, the exo torque it would add,
and how much positive work the hip muscles still do with vs without the exo.
Run: ~/venvs/exo_sim/bin/python vb_video.py [--subj AB05] [--speed s1] [--peak 2] [--secs 6] [--slow 0.5] [--out vb_AB05.mp4]"""
import argparse, sys, numpy as np, h5py, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, FFMpegWriter
from matplotlib.patches import Arc, FancyArrowPatch, Circle, FancyBboxPatch
sys.argv_save = sys.argv[:]; sys.argv = sys.argv[:1]
import virtual_bench as vb, virtual_bench2 as v2
sys.argv = sys.argv_save
sys.path.insert(0, str(vb.ROOT / "kinematic_control"))
from kinematic_control.estimation.phase_portrait.phase_portrait import PhasePortrait, load_lookup
from kinematic_control.torque_map import TorqueMap
from kinematic_control.safety import make_leg_safety

ap = argparse.ArgumentParser()
ap.add_argument("--subj", default="AB05"); ap.add_argument("--speed", default="s1"); ap.add_argument("--peak", type=float, default=2.0)
ap.add_argument("--secs", type=float, default=6.0); ap.add_argument("--slow", type=float, default=0.5); ap.add_argument("--fps", type=int, default=30)
ap.add_argument("--out", default=None)
a = ap.parse_args()
out = a.out or f"vb_{a.subj}_{a.peak:g}Nm.mp4"
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"
GRAY, BLUE, GREEN, RED = "#9a9892", "#2a78d6", "#1f9d55", "#d64545"
plt.rcParams.update({"font.size": 13, "axes.edgecolor": INK2, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2})

# ---- data + controller (same calls as virtual_bench_final.py)
si = vb.SUBJECTS.index(a.subj); mass = vb.MASS[si]
with h5py.File(vb.REZNICK) as f:
    hip, mom, T = vb.load_trial(f, a.subj, a.speed)
    tr = f[f"Normalized/{a.subj}/Walk/{a.speed}/i0"]
    det = tr["events/StrideDetails"][()]; leg = det[3].astype(int)
    kn = tr["jointAngles/KneeAngles"][:, 0, :]
    ok = (leg == 1) & np.isfinite(tr["jointAngles/HipAngles"][:, 0, :]).all(1) & np.isfinite(tr["jointMoments/HipMoment"][:, 0, :]).all(1)
    kn = kn[ok]
t, ang, mk, ph = vb.glue(hip, mom, T)
_, knee, _, _ = vb.glue(kn, mom, T)
q, qd, qdd = vb.smooth_derivs(ang); arm, _ = vb.arm_torque(q, qd, qdd)
vb.LAG_S = .07
tm, fault = v2.run_variant(ang, (PhasePortrait, TorqueMap, load_lookup, make_leg_safety), a.peak, 0.0, None, max(2., a.peak), min(20., 10 * a.peak))
M = mk * mass                       # human hip torque, Nm (+ = flexion)
tau = tm - arm                      # net exo torque on the leg: motor minus arm inertia/drag
P_bio, P_h = M * qd, (M - tau) * qd
keep = t > vb.SKIP_S
pct = 100 * (np.clip(P_h[keep], 0, None).sum() / np.clip(P_bio[keep], 0, None).sum() - 1)
print(f"{a.subj} {a.speed} {a.peak} Nm: hip muscle +work {pct:+.2f}% vs no exo (whole walk), fault {fault}")

t0 = vb.SKIP_S + 1.0; i0 = int(t0 * vb.FS); i1 = int((t0 + a.secs) * vb.FS)
dt = 1 / vb.FS
Wb = np.cumsum(np.clip(P_bio[i0:i1], 0, None)) * dt; Wh = np.cumsum(np.clip(P_h[i0:i1], 0, None)) * dt
Wo = np.cumsum(np.clip(((M + arm) * qd)[i0:i1], 0, None)) * dt          # exo worn, motor off: only the arm acts
Co, Ch = 100 * (Wo / np.maximum(Wb, 1e-9) - 1), 100 * (Wh / np.maximum(Wb, 1e-9) - 1)
jstart = int(np.argmax(Wb > 1.0))                                              # % is noisy until ~1 J has been done
nframes = int(a.secs / a.slow * a.fps)
fidx = (i0 + np.arange(nframes) * (a.slow / a.fps) * vb.FS).astype(int)
WIN = 2.5

# ---- figure
fig = plt.figure(figsize=(16, 9), dpi=120)
gs = fig.add_gridspec(3, 2, width_ratios=(1, 1.55), height_ratios=(1, 1, .8), hspace=.45, wspace=.12, left=.04, right=.97, top=.86, bottom=.07)
fig.suptitle("Virtual Bench of Exo Controller Effect on Recorded Walking", fontsize=20, fontweight="bold", color=INK, y=.975)
fig.text(.5, .915, f"Real walking data from Reznick et al. 2021 fed through controller code with {a.peak:g} Nm cap, 70 ms lag and {a.slow:g}x speed",
         ha="center", fontsize=12.5, color=INK2)
axL = fig.add_subplot(gs[:, 0]); axL.set_aspect("equal"); axL.set_xlim(-.75, .75); axL.set_ylim(-1.05, .55); axL.axis("off")
axM = fig.add_subplot(gs[0, 1]); axE = fig.add_subplot(gs[1, 1], sharex=axM); axW = fig.add_subplot(gs[2, 1])
for x in (axM, axE):
    x.grid(axis="y", color=GRID); x.axhline(0, color=INK2, lw=.8)
    for s in ("top", "right"): x.spines[s].set_visible(False)
axM.set_title("Human Hip Torque", loc="center", fontweight="bold", color=INK); axM.set_ylabel("Nm, + = flexion")
axE.set_title("Exo Torque on the Leg", loc="center", fontweight="bold", color=INK); axE.set_ylabel("Nm, + = flexion")
axE.set_xlabel("Time (s)")
mlim = np.abs(M[i0:i1]).max() * 1.15; axM.set_ylim(-mlim, mlim); axE.set_ylim(-a.peak * 1.4, a.peak * 1.4)
tt = t - t0
lM, = axM.plot([], [], color=INK, lw=2.2)
lE, = axE.plot([], [], color=BLUE, lw=2.2)
cM = axM.axvline(0, color=INK2, lw=1, ls=(0, (3, 3))); cE = axE.axvline(0, color=INK2, lw=1, ls=(0, (3, 3)))
fillE = [None]
from matplotlib.patches import Patch
axE.legend(handles=[Patch(color=GREEN, alpha=.25, label="Exo pushing with the hip's motion")], frameon=False, fontsize=11, loc="upper left")
# work bars: % change vs no exo, building up over the clip
axW.set_title("Hip Muscle Positive Work vs No Exo", loc="center", fontweight="bold", color=INK)
xl = max(abs(Co[-1]), abs(Ch[-1])) * 1.9; axW.set_xlim(-xl, xl); axW.set_ylim(-.6, 1.6)
axW.set_yticks([1, 0], ["Exo worn,\nmotor off", "Exo worn,\ncontroller on"]); axW.set_xlabel("% change")
axW.axvline(0, color=INK2, lw=1); axW.grid(axis="x", color=GRID)
axW.xaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, _: f"{v:+.0f}%" if v else "0"))
for s_ in ("top", "right"): axW.spines[s_].set_visible(False)
bB = axW.barh(1, 0, color=GRAY, height=.6)[0]; bH = axW.barh(0, 0, color=BLUE, height=.6)[0]
tB = axW.text(0, 1, "", va="center", fontsize=13, fontweight="bold", color=INK); tH = axW.text(0, 0, "", va="center", fontsize=13, fontweight="bold", color=INK)
axW.text(.99, 1.0, "more work", transform=axW.transAxes, ha="right", va="top", fontsize=10, color=INK2)
axW.text(.01, 1.0, "less work", transform=axW.transAxes, ha="left", va="top", fontsize=10, color=INK2)

# leg drawing
TH, SH = .42, .42
torso, = axL.plot([], [], color=INK, lw=7, solid_capstyle="round")
thigh, = axL.plot([], [], color=INK, lw=9, solid_capstyle="round")
shank, = axL.plot([], [], color=INK, lw=8, solid_capstyle="round")
foot, = axL.plot([], [], color=INK, lw=7, solid_capstyle="round")
exoarm, = axL.plot([], [], color=BLUE, lw=14, solid_capstyle="round", alpha=.85)
axL.add_patch(Circle((0, 0), .07, color=BLUE, zorder=5)); axL.add_patch(Circle((0, 0), .03, color="white", zorder=6))
arrow = [None]
tT = axL.text(0, .45, "", ha="center", fontsize=16, fontweight="bold")
tS = axL.text(0, .37, "", ha="center", fontsize=12, color=INK2)
axL.text(0, -1.0, "Blue: motor and exo thigh\nArrow: exo torque direction", ha="center", fontsize=12, color=INK2)


def seg(p, ang_deg, L):
    r = np.deg2rad(ang_deg); return p + L * np.array([np.sin(r), -np.cos(r)])


def draw(k):
    i = fidx[k]; tn = tt[i]
    hipP = np.array([0., 0.]); kP = seg(hipP, ang[i], TH); aP = seg(kP, ang[i] - knee[i], SH)
    toe = aP + np.array([.13, 0])
    torso.set_data([0, -.03], [0, .3]); thigh.set_data(*zip(hipP, kP)); shank.set_data(*zip(kP, aP)); foot.set_data(*zip(aP, toe))
    exoarm.set_data(*zip(hipP, seg(hipP, ang[i], TH * .6)))
    if arrow[0] is not None: arrow[0].remove()
    tq = tau[i]; helping = tq * qd[i] > 0; col = GREEN if helping else RED
    span = 25 + 140 * min(1, abs(tq) / a.peak)
    base = 90                                # arc drawn above the motor
    a1, a2 = (base - span / 2, base + span / 2)
    r = .16; th = np.deg2rad(np.linspace(a1, a2, 30)) if tq > 0 else np.deg2rad(np.linspace(a2, a1, 30))
    # + flexion swings the thigh forward (counter-clockwise in this view)
    xy = np.c_[r * np.cos(th), r * np.sin(th)]
    arrow[0] = FancyArrowPatch(path=matplotlib.path.Path(xy), arrowstyle=f"-|>,head_length={6 + 10 * min(1, abs(tq) / a.peak)},head_width={4 + 6 * min(1, abs(tq) / a.peak)}",
                               color=col, lw=2 + 5 * min(1, abs(tq) / a.peak), alpha=.9 if abs(tq) > .1 else .25, zorder=4)
    axL.add_patch(arrow[0])
    tT.set_text(f"Exo torque {tq:+.2f} Nm"); tT.set_color(col if abs(tq) > .1 else INK2)
    m = (tt > tn - WIN) & (tt <= tn)
    lM.set_data(tt[m], M[m]); lE.set_data(tt[m], tau[m])
    axM.set_xlim(tn - WIN, tn + .15); cM.set_xdata([tn, tn]); cE.set_xdata([tn, tn])
    if fillE[0] is not None: fillE[0].remove()
    pos = (tau[m] * qd[m]) > 0
    fillE[0] = axE.fill_between(tt[m], 0, tau[m], where=pos, color=GREEN, alpha=.25, lw=0, interpolate=True)
    j = max(i - i0, jstart)
    for bar, txt, c, y in ((bB, tB, Co[j], 1), (bH, tH, Ch[j], 0)):
        bar.set_width(c); txt.set_text(f"{c:+.1f}%")
        txt.set_position((c + (xl * .03 if c >= 0 else -xl * .03), y)); txt.set_ha("left" if c >= 0 else "right")
    return []


anim = FuncAnimation(fig, draw, frames=nframes, blit=False)
anim.save(out, writer=FFMpegWriter(fps=a.fps, bitrate=6000), dpi=120)
print(out, f"clip: {100 * (Wh[-1] / Wb[-1] - 1):+.2f}%")
