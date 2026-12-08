"""MuJoCo viewer on the exo bench model plus a small control panel: type each side's extension/flexion angles and
the shared K, B and dt, press Apply, and the arms switch to the new settings on the fly.

Usage:  python exo_gui.py [MODEL.xml]

id1 = LEFT, id2 = RIGHT (defaults are the bench targets, 50/110 and 30/90).
Enable / Disable works like the real drive: disabled means zero torque, so the arms hang still where gravity and
friction leave them. Enabling starts each controller from where its arm is, the left one heading to flexion and
the right one to extension so they swing half a cycle apart (both to flexion if "In phase" is ticked).
Apply keeps each arm's current state and re-aims its target curve from where the target is now to the new goal,
over the new dt. Reset disables the motors and lets the arms settle to their hanging rest again.
The panel also shows each arm's angle, how far forward of vertical it is (the two sides have different joint
frames, ~35 deg apart per the bench gravity fit), commanded torque and the last measured swing period.
"""

import argparse
import time
import tkinter as tk

import mujoco
import mujoco.viewer
import numpy as np

from exo_controller import EXTENSION, FLEXION, ExoController, _pair

SETTLE_S = 10.0  # s of unpowered sim used to find the hanging rest on Reset

p = argparse.ArgumentParser()
p.add_argument("model", nargs="?", default="exo_bench.xml")
args = p.parse_args()

m = mujoco.MjModel.from_xml_path(args.model)
d = mujoco.MjData(m)
joints = []
for mid in "12":
    i = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"hip_id{mid}")]
    a = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"motor_id{mid}")
    joints.append((i, a))


def vertical_deg(mid):
    """Joint angle (deg) at which arm id<mid> hangs straight down: each side has its own joint frame."""
    i = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"hip_id{mid}")]
    b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"arm_id{mid}")
    d.qpos[:] = 0.0
    mujoco.mj_kinematics(m, d)
    mujoco.mj_comPos(m, d)
    c = d.xipos[b] - d.xpos[b]
    return -np.degrees(np.arctan2(-c[0], -c[2]))  # at q = 0 the arm sits this far from vertical, + = forward


vertical = [vertical_deg(mid) for mid in "12"]

root = tk.Tk()
root.title("Exo bench controller")
fields = {}
tk.Label(root, text="").grid(row=0, column=0)
tk.Label(root, text="Left (id1)").grid(row=0, column=1)
tk.Label(root, text="Right (id2)").grid(row=0, column=2)
for row, (name, defaults) in enumerate([("Extension (deg)", (50, 30)), ("Flexion (deg)", (110, 90))], start=1):
    tk.Label(root, text=name).grid(row=row, column=0, sticky="w", padx=6, pady=2)
    for col, default in enumerate(defaults):
        e = tk.Entry(root, width=8)
        e.insert(0, str(default))
        e.grid(row=row, column=col + 1, padx=6, pady=2)
        fields[(name.split()[0], col)] = e
for row, (name, default) in enumerate([("K (Nm/deg)", 0.1), ("B (Nm·s/deg)", 0.01), ("dt (s)", 1.0)], start=3):
    tk.Label(root, text=name).grid(row=row, column=0, sticky="w", padx=6, pady=2)
    e = tk.Entry(root, width=8)
    e.insert(0, str(default))
    e.grid(row=row, column=1, padx=6, pady=2)
    fields[name.split()[0]] = e
in_phase = tk.BooleanVar()
tk.Checkbutton(root, text="In phase", variable=in_phase).grid(row=6, column=0, sticky="w", padx=6)
status = tk.Label(root, text="", fg="red")
status.grid(row=8, column=0, columnspan=3)
readout = tk.Label(root, text="", font=("Courier", 10), justify="left")
readout.grid(row=9, column=0, columnspan=3, padx=6, pady=6)


def read_params():
    v = {k: float(e.get()) for k, e in fields.items()}
    if v["dt"] <= 0 or v["K"] < 0 or v["B"] < 0:
        raise ValueError("need dt > 0, K >= 0, B >= 0")
    for side, label in enumerate(("left", "right")):
        if v[("Flexion", side)] - v[("Extension", side)] <= 20:
            raise ValueError(f"{label}: flexion must be > extension + 20 (the switch fires 10 deg before each end)")
    return v


arms = []        # (qpos index, actuator, controller or None while disabled)
periods = {}     # actuator -> [last flexion entry time, last period]
enabled = False


def set_enabled(on):
    global enabled
    enabled = on
    enable_btn.config(text="Disable" if on else "Enable", relief="sunken" if on else "raised",
                      bg="pale green" if on else root.cget("bg"))


def toggle_enable():
    if enabled:
        for n, (i, a, _) in enumerate(arms):
            arms[n] = (i, a, None)
        set_enabled(False)
        return
    try:
        v = read_params()
    except ValueError as err:
        status.config(text=str(err))
        return
    status.config(text="")
    for n, (i, a, _) in enumerate(arms):
        state = FLEXION if n == 0 or in_phase.get() else EXTENSION
        c = ExoController(v[("Extension", n)], v[("Flexion", n)], v["K"], v["B"], v["dt"], start_state=state, seed=n)
        c.start(d.time, np.degrees(d.qpos[i]))
        arms[n] = (i, a, c)
        periods[a] = [None, None]
    set_enabled(True)


def reset():
    global arms, t_wall
    mujoco.mj_resetData(m, d)
    while d.time < SETTLE_S:
        mujoco.mj_step(m, d)
    d.time = 0.0
    arms = [(i, a, None) for i, a in joints]
    for _, a in joints:
        periods[a] = [None, None]
    set_enabled(False)
    t_wall = time.time()


def apply():
    try:
        v = read_params()
    except ValueError as err:
        status.config(text=str(err))
        return
    status.config(text="")
    for n, (_, _, c) in enumerate(arms):
        if c is None:
            continue
        q_now = c.target(d.time)
        c.q_des = (v[("Extension", n)], v[("Flexion", n)])
        c.K, c.B, c.dt = _pair(v["K"]), _pair(v["B"]), _pair(v["dt"])
        c.segments, c.q_last, c.t_free = [], q_now, d.time
        c._enter(c.state, d.time)


buttons = tk.Frame(root)
buttons.grid(row=7, column=0, columnspan=3, pady=4)
enable_btn = tk.Button(buttons, text="Enable", width=8, command=toggle_enable)
enable_btn.pack(side="left", padx=4)
tk.Button(buttons, text="Apply", command=apply).pack(side="left", padx=4)
tk.Button(buttons, text="Reset", command=reset).pack(side="left", padx=4)
root.bind("<Return>", lambda _: apply())

reset()
viewer = mujoco.viewer.launch_passive(m, d)
t_wall = time.time()
torques = {}


def tick():
    if not viewer.is_running():
        root.destroy()
        return
    while d.time < time.time() - t_wall:
        for i, a, c in arms:
            tau = 0.0
            if c is not None:
                was = c.state
                tau = c.step(d.time, np.degrees(d.qpos[i]), np.degrees(d.qvel[i]))
                if was != FLEXION and c.state == FLEXION:
                    last = periods[a][0]
                    periods[a] = [d.time, d.time - last if last is not None else None]
            d.ctrl[a] = torques[a] = tau
        mujoco.mj_step(m, d)
    viewer.sync()
    lines = ["          angle  fwd of vert  torque  period"]
    for n, (i, a, c) in enumerate(arms):
        per = periods[a][1]
        q = np.degrees(d.qpos[i])
        lines.append(f"{('L', 'R')[n]} id{n + 1}  {q:6.1f}°  {q - vertical[n]:+6.1f}°   {torques.get(a, 0):+5.2f} Nm  "
                     + (f"{per:4.2f} s" if per else "  -  "))
    readout.config(text="\n".join(lines))
    root.after(10, tick)


root.protocol("WM_DELETE_WINDOW", lambda: (viewer.close(), root.destroy()))
root.after(10, tick)
root.mainloop()
