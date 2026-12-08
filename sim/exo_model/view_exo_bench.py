"""Open the MuJoCo viewer on the exo bench model with both arms running the copied controller, in real time.

Usage:  python view_exo_bench.py [MODEL.xml] [--K 0.1] [--B 0.01] [--dt 1.0] [--ext 60] [--flex 120] [--off] [--in-phase]

--off leaves the motors unpowered so the arms just hang and swing under gravity and friction.
--in-phase starts both arms the same way (they then swing together); by default they start half a cycle apart.
"""

import argparse
import time

import mujoco
import mujoco.viewer
import numpy as np

from exo_controller import EXTENSION, FLEXION, ExoController

p = argparse.ArgumentParser()
p.add_argument("model", nargs="?", default="exo_bench.xml")
p.add_argument("--K", type=float, default=0.1)
p.add_argument("--B", type=float, default=0.01)
p.add_argument("--dt", type=float, default=1.0)
p.add_argument("--ext", type=float, default=60.0)
p.add_argument("--flex", type=float, default=120.0)
p.add_argument("--off", action="store_true")
p.add_argument("--in-phase", action="store_true")
args = p.parse_args()

m = mujoco.MjModel.from_xml_path(args.model)
d = mujoco.MjData(m)
arms = []
for mid in "12":
    i = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"hip_id{mid}")]
    a = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"motor_id{mid}")
    # The two controllers are independent, so their phase is set only by how they start. Unless --in-phase,
    # id2 starts at the flexion end heading to extension, half a cycle from id1, like legs in walking.
    if mid == "1" or args.in_phase:
        q0, state = args.ext + 5, FLEXION
    else:
        q0, state = args.flex - 5, EXTENSION
    d.qpos[i] = np.radians(q0)
    c = ExoController(args.ext, args.flex, args.K, args.B, args.dt, start_state=state)
    c.start(0.0, q0)
    arms.append((i, a, c))

with mujoco.viewer.launch_passive(m, d) as v:
    t_wall = time.time()
    while v.is_running():
        for i, a, c in arms:
            d.ctrl[a] = 0.0 if args.off else c.step(d.time, np.degrees(d.qpos[i]), np.degrees(d.qvel[i]))
        mujoco.mj_step(m, d)
        v.sync()
        lag = d.time - (time.time() - t_wall)
        if lag > 0:
            time.sleep(lag)
