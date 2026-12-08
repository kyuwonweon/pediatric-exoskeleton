"""Render a bench replay as an MP4: the simulated arm (solid) next to a transparent ghost arm that follows the real
recorded angle, with a scrolling angle and torque plot (sim vs real) underneath.

Usage:  MUJOCO_GL=egl python render_replay_video.py MODEL.xml USB_LOG.csv OUT.mp4 [--motor 2] [--fps 30] [--window 8]

The sim runs closed-loop exactly as in replay_exo_bench.py: it starts at the recorded angle at enable and then
never sees the real data again. The ghost is only drawn, never simulated.

With --real-switches the sim's state machine switches at the logged switch times instead of deciding itself. The
real board switches on a noisy speed reading, so self-decided switches drift out of phase over many cycles; with
the logged times the video stays in phase and what is left is the model's own error. Target curve, torque and
motion are still all simulated.
"""

import argparse

import imageio.v2 as imageio
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
import pandas as pd
from scipy.signal import savgol_filter

from exo_controller import ExoController

p = argparse.ArgumentParser()
p.add_argument("model"); p.add_argument("log"); p.add_argument("out")
p.add_argument("--motor", default="2")
p.add_argument("--fps", type=int, default=30)
p.add_argument("--window", type=float, default=8.0, help="seconds of plot shown at once")
p.add_argument("--real-switches", action="store_true", help="switch states at the logged times (stays in phase)")
args = p.parse_args()
W, H3D, HPLOT = 960, 540, 360

# Real trial, read the same way as replay_exo_bench.py.
log = pd.read_csv(args.log)
run = log[log.run == 1].reset_index(drop=True)
t_log = (run.board_ms - run.board_ms[0]).values / 1000
q_ext = run.q_des[run.state == 0].iloc[0]
q_flex = run.q_des[run.state == 1].iloc[0]
K, B, dt = run.groupby(["K", "B", "dt"]).size().idxmax()
ctrl = ExoController(q_ext, q_flex, K, B, dt, start_state=int(run.state[0]))
tau_real = savgol_filter(run.tau_des.values, 9, 2)  # B x noisy drive velocity makes the raw torque spiky

m = mujoco.MjModel.from_xml_path(args.model)
m.vis.global_.offwidth, m.vis.global_.offheight = max(W, m.vis.global_.offwidth), max(H3D, m.vis.global_.offheight)
d, ghost = mujoco.MjData(m), mujoco.MjData(m)
jnt = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"hip_id{args.motor}")
i, a = m.jnt_qposadr[jnt], mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"motor_id{args.motor}")
arm_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"arm_id{args.motor}")
other_arm = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"arm_id{'1' if args.motor == '2' else '2'}")
d.qpos[i] = np.radians(run.pos[0])
lead = ctrl.start_from_log(t_log, run.theta_des.values, run.pos[0])
if lead > 0:
    print(f"log starts {lead:.2f} s into the drive's first target curve")
switches = []  # (time, new state) from the log, used with --real-switches
if args.real_switches:
    ctrl.follow_switches()
    sw = np.flatnonzero(np.diff(run.state.values) != 0) + 1
    switches = [(t_log[s], int(run.state[s])) for s in sw]

# Closed-loop sim over the whole trial, saving a state at each video frame.
t_frames = np.arange(0.0, t_log[-1], 1.0 / args.fps)
sim_t, sim_q, sim_tau, frame_qpos = [], [], [], []
k = 0
while d.time < t_log[-1]:
    while switches and switches[0][0] <= d.time:
        ctrl.enter(switches.pop(0)[1], d.time)
    q, qd = np.degrees(d.qpos[i]), np.degrees(d.qvel[i])
    d.ctrl[a] = ctrl.step(d.time, q, qd)
    sim_t.append(d.time); sim_q.append(q); sim_tau.append(d.ctrl[a])
    while k < len(t_frames) and t_frames[k] <= d.time:
        frame_qpos.append(d.qpos.copy())
        k += 1
    mujoco.mj_step(m, d)
sim_t, sim_q, sim_tau = map(np.array, (sim_t, sim_q, sim_tau))
real_q_frames = np.interp(t_frames[:len(frame_qpos)], t_log, run.pos.values)

# Scrolling plot, redrawn per frame by moving the x-limits.
fig, (ax_q, ax_t) = plt.subplots(2, 1, figsize=(W / 100, HPLOT / 100), dpi=100, sharex=True)
fig.subplots_adjust(left=0.08, right=0.98, top=0.88, bottom=0.13, hspace=0.15)
ax_q.plot(t_log, run.pos, color="tab:blue", lw=1.5, label="real")
ax_q.plot(sim_t, sim_q, color="tab:orange", lw=1.5, label="sim")
ax_q.set_ylabel("angle (deg)")
ax_q.legend(loc="upper right", fontsize=8, ncol=2)
ax_t.plot(t_log, tau_real, color="tab:blue", lw=1.2)
ax_t.plot(sim_t, sim_tau, color="tab:orange", lw=1.2)
ax_t.set_ylabel("torque (Nm)")
ax_t.set_xlabel("time (s)")
fig.suptitle(f"id{args.motor} bench replay  K={K:g}  B={B:g}  dt={dt:g}  targets {q_ext:g}/{q_flex:g} deg   "
             "(orange = sim, blue = real)" + ("   switches from real log" if args.real_switches else ""), fontsize=9)
cursors = [ax.axvline(0, color="k", lw=0.8) for ax in (ax_q, ax_t)]
for ax in (ax_q, ax_t):
    ax.grid(alpha=0.3)

renderer = mujoco.Renderer(m, height=H3D, width=W)
cam = mujoco.MjvCamera()
cam.type = mujoco.mjtCamera.mjCAMERA_FREE
cam.lookat[:] = (0.0, m.body_pos[arm_body][1], m.body_pos[arm_body][2] - 0.12)
# Film each arm from its own outer side, so the hip shell isn't between the camera and the arm.
cam.distance, cam.azimuth, cam.elevation = 0.75, 90.0 if m.body_pos[arm_body][1] < 0 else -90.0, -5.0
opt, pert = mujoco.MjvOption(), mujoco.MjvPerturb()

with imageio.get_writer(args.out, fps=args.fps, codec="libx264", quality=8, macro_block_size=8) as out:
    for n, qpos in enumerate(frame_qpos):
        t = t_frames[n]
        d.qpos[:] = qpos
        mujoco.mj_forward(m, d)
        ghost.qpos[:] = qpos
        ghost.qpos[i] = np.radians(real_q_frames[n])
        mujoco.mj_kinematics(m, ghost)
        renderer.update_scene(d, cam, opt)
        scn = renderer.scene
        for g in range(scn.ngeom):  # the other arm hangs right behind this one in the side view, so hide it
            geom = scn.geoms[g]
            if geom.objtype == mujoco.mjtObj.mjOBJ_GEOM and m.geom_bodyid[geom.objid] == other_arm:
                geom.rgba[3] = 0.0
        n0 = scn.ngeom
        mujoco.mjv_addGeoms(m, ghost, opt, pert, mujoco.mjtCatBit.mjCAT_DYNAMIC, scn)
        for g in range(n0, scn.ngeom):
            geom = scn.geoms[g]
            mine = geom.objtype == mujoco.mjtObj.mjOBJ_GEOM and m.geom_bodyid[geom.objid] == arm_body
            geom.rgba[:] = (0.25, 0.55, 1.0, 0.35) if mine else (0, 0, 0, 0)
        img3d = renderer.render()

        lo = max(0.0, t - args.window * 0.75)
        ax_q.set_xlim(lo, lo + args.window)
        for c in cursors:
            c.set_xdata([t, t])
        fig.canvas.draw()
        plot = np.asarray(fig.canvas.buffer_rgba())[..., :3]
        out.append_data(np.vstack([img3d, plot]))
renderer.close()
print(f"wrote {args.out}: {len(frame_qpos)} frames, {len(frame_qpos) / args.fps:.1f} s")
