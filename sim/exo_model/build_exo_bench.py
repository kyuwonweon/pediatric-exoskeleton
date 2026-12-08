"""Build a MuJoCo model of the hip exo hanging on the bench (motor arms id1 and id2, unloaded).

Usage:  python build_exo_bench.py PLANT_PARAMS.npz OUT.xml [--arm-length 0.15]

Each motor arm is one body on a horizontal hinge whose angle (rad) equals the motor's reported angle.
The bench fit gives, per motor, the torque the motor must supply:
    tau = J qdd + Fc sign(qd) + Fv qd + A cos(q - q_peak)
and each term maps onto a MuJoCo setting:
    gravity  A cos(q - q_peak)  ->  arm mass m = A / (g r) with its centre of mass placed so it hangs at q_peak - 90 deg
    Fc                          ->  joint frictionloss
    Fv                          ->  joint damping
    J                           ->  arm inertia m r^2 + joint armature (rotor and gearbox, reflected)
The arm length r is NOT identified by a hanging test (only m r and the total J are), so it is a free choice
here. It matters once the arm is strapped to a moving thigh, so measure the real centre of mass before then.

The drive also adds torque the fit above cannot see, because it is part of the measured motor torque: even at a zero
command it delivers about -c qdd (its current loop does not hold zero while the rotor accelerates). The 2026-10-28
K=B=0 swing and transparency logs give c = 0.027 (id1) and 0.021 (id2) kg m^2. In the sim the motor only gives the
commanded torque, so c is added to the armature. analysis/fit_joint.py stores c as drive_inertia_id1/2 in the params
file; --drive-inertia overrides it, and these numbers are the fallback when the file has none.
"""

import argparse

import numpy as np

G = 9.81

p = argparse.ArgumentParser()
p.add_argument("params")
p.add_argument("out")
p.add_argument("--arm-length", type=float, default=0.24, help="distance from hinge to arm centre of mass (m)")
p.add_argument("--drive-inertia", type=float, nargs=2, metavar=("ID1", "ID2"),
               help="inertia-like drive torque per motor, added to the armature (kg m^2); 0 0 for the bare plant "
                    "(default: drive_inertia_id1/2 from the params file, else 0.0267 0.0210)")
args = p.parse_args()
P = np.load(args.params)
if args.drive_inertia is None:
    args.drive_inertia = [float(P[f"drive_inertia_id{i}"]) if f"drive_inertia_id{i}" in P.files else c
                          for i, c in (("1", 0.0267), ("2", 0.0210))]
r = args.arm_length

HIP_Y = 0.15  # arm pivots, left and right of the centre (m)


def hip_shell(n=14, a=0.13, b=HIP_Y - 0.03, height=0.10, thick=0.008):
    """Display-only C-shaped hip shell seen from above: a band around the back (+x) and sides, open at the front (-x),
    made of n flat boxes along a half-ellipse with depth a and half-width b. No mass, no collisions."""
    phi = np.linspace(-np.pi / 2, np.pi / 2, n + 1)
    pts = np.c_[a * np.cos(phi), b * np.sin(phi)]
    geoms = []
    for p0, p1 in zip(pts[:-1], pts[1:]):
        mid, seg = (p0 + p1) / 2, p1 - p0
        yaw = np.arctan2(seg[1], seg[0])
        geoms.append(f'<geom type="box" pos="{mid[0]:.4f} {mid[1]:.4f} 1.0" size="{np.hypot(*seg) / 2 + 0.002:.4f} {thick / 2} '
                     f'{height / 2}" euler="0 0 {yaw:.4f}" contype="0" conaffinity="0" rgba="0.6 0.6 0.6 1"/>')
    for y in (HIP_Y, -HIP_Y):  # motor housings (AKE60-8: 69 mm across, 25 mm thick) between shell and arm
        y0 = np.sign(y) * b
        geoms.append(f'<geom type="cylinder" fromto="0 {y0:.4f} 1.0 0 {y:.4f} 1.0" size="0.0345" contype="0" conaffinity="0" '
                     f'rgba="0.15 0.15 0.15 1"/>')
    return "\n    ".join(geoms)


CUFF_DIST = 0.25  # cuff centre, measured down the link from the motor shaft (m)
LINK_INSET = 0.03  # how far the link bends inward from the motor to the cuff (m)


def front_dir(u, q_hang):
    """Unit vector in the arm's swing plane, perpendicular to the link, pointing to the front (-x) when the arm hangs."""
    v = np.array([-u[2], 0.0, u[0]])
    return -v if v[0] * np.cos(q_hang) + v[2] * np.sin(q_hang) > 0 else v


def box_strip(pts, width_dir, half_width, half_thick, rgba):
    """Flat boxes joining successive points; each box's width lies along width_dir. Display only."""
    geoms = []
    for p0, p1 in zip(pts[:-1], pts[1:]):
        mid, seg = (p0 + p1) / 2, p1 - p0
        x = seg / np.linalg.norm(seg)
        y = width_dir - np.dot(width_dir, x) * x
        y /= np.linalg.norm(y)
        geoms.append(f'<geom type="box" pos="{mid[0]:.4f} {mid[1]:.4f} {mid[2]:.4f}" size="{np.linalg.norm(seg) / 2 + 0.002:.4f} '
                     f'{half_width:.4f} {half_thick:.4f}" xyaxes="{x[0]:.4f} {x[1]:.4f} {x[2]:.4f} {y[0]:.4f} {y[1]:.4f} {y[2]:.4f}" '
                     f'mass="0" contype="0" conaffinity="0" rgba="{rgba}"/>')
    return geoms


def leg_link(u, side, q_hang, n=12, width=0.03, thick=0.005):
    """Display-only flat link: runs down from the motor shaft, curves inward by LINK_INSET to the cuff's outer side,
    then straight to just below the cuff. Its mass is part of the arm's fitted mass, so it has none here."""
    out = np.array([0.0, side, 0.0])
    s = np.linspace(0, CUFF_DIST + 0.05, n + 1)
    bend = LINK_INSET * (1 - np.cos(np.pi * np.clip(s / CUFF_DIST, 0, 1))) / 2  # smooth S from 0 to LINK_INSET
    pts = [si * u - bi * out for si, bi in zip(s, bend)]
    return "\n      ".join(box_strip(pts, front_dir(u, q_hang), width / 2, thick / 2, "0.55 0.42 0.25 1"))


def thigh_cuff(u, side, q_hang, dist=CUFF_DIST, r_side=0.055, r_front=0.065, n=24, height=0.08, thick=0.008):
    """Display-only oval thigh cuff in the arm's body frame, centred `dist` down the link (direction u). It is a closed
    ring around the thigh, r_side wide left-right and r_front deep front-back, touching the link on the outer side.
    Its mass is already part of the arm's fitted mass, so it has none here. No collisions."""
    out = np.array([0.0, side, 0.0])  # lateral, pointing away from the body centre
    v = front_dir(u, q_hang)
    c = dist * u - (LINK_INSET + r_side) * out  # the link has bent inward by LINK_INSET by the time it reaches the cuff
    phi = np.linspace(0, 2 * np.pi, n + 1)
    pts = [c + r_side * np.cos(f) * out + r_front * np.sin(f) * v for f in phi]
    geoms = []
    for p0, p1 in zip(pts[:-1], pts[1:]):
        mid, seg = (p0 + p1) / 2, p1 - p0
        x = seg / np.linalg.norm(seg)
        y = np.cross(u, x)
        geoms.append(f'<geom type="box" pos="{mid[0]:.4f} {mid[1]:.4f} {mid[2]:.4f}" size="{np.linalg.norm(seg) / 2 + 0.002:.4f} '
                     f'{thick / 2} {height / 2}" xyaxes="{x[0]:.4f} {x[1]:.4f} {x[2]:.4f} {y[0]:.4f} {y[1]:.4f} {y[2]:.4f}" '
                     f'mass="0" contype="0" conaffinity="0" rgba="0.75 0.6 0.4 1"/>')
    return "\n      ".join(geoms)


bodies, actuators = [], []
# The arms sit side by side along y (left-right) and hinge about y, so they swing front-back in the x-z plane.
for k, (m_id, y) in enumerate((("1", HIP_Y), ("2", -HIP_Y))):
    J, Fc, Fv, Gc, Gs = P[f"plant_id{m_id}"]
    A = np.hypot(Gc, Gs)
    q_peak = np.arctan2(Gs, Gc)  # angle where holding against gravity costs the most (arm horizontal)
    q_hang = q_peak - np.pi / 2  # stable hanging angle
    mass = A / (G * r)
    # A rotation q about +y takes body-frame (cos th, 0, sin th) to height r sin(th - q); it is lowest at q = th + 90 deg.
    th = q_hang - np.pi / 2
    com = (r * np.cos(th), 0.0, r * np.sin(th))
    i_com = 1e-5  # point-like arm; all rotational inertia beyond m r^2 goes into the armature
    armature = J - mass * r**2 - i_com
    if armature < 0:
        raise SystemExit(f"id{m_id}: arm length {r} m gives m r^2 > fitted J; choose a shorter arm")
    armature += args.drive_inertia[k]
    bodies.append(f"""
    <body name="arm_id{m_id}" pos="0 {y} 1.0">
      <joint name="hip_id{m_id}" type="hinge" axis="0 1 0" damping="{Fv:.5f}" frictionloss="{Fc:.5f}" armature="{armature:.5f}"/>
      <inertial pos="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" mass="{mass:.5f}" diaginertia="{i_com} {i_com} {i_com}"/>
      {leg_link(np.array(com) / r, np.sign(y), q_hang)}
      {thigh_cuff(np.array(com) / r, np.sign(y), q_hang)}
    </body>""")
    # ctrl is the drive's commanded torque; the motor delivers torque_scale of it (fit_plant.py), so that is the gear.
    gear = float(P[f"torque_scale_id{m_id}"]) if f"torque_scale_id{m_id}" in P.files else 1.0
    actuators.append(f'    <motor name="motor_id{m_id}" joint="hip_id{m_id}" gear="{gear:.3f}" ctrlrange="-9 9" ctrllimited="true"/>')
    print(f"id{m_id}: mass {mass:.3f} kg at r={r} m, hangs at {np.degrees(q_hang):.1f} deg, armature {armature:.4f} kg m^2 "
          f"(arm {mass * r**2:.4f}), frictionloss {Fc:.3f} Nm, damping {Fv:.4f} Nm s/rad")

xml = f"""<mujoco model="hip_exo_bench">
  <!-- Generated by build_exo_bench.py from {args.params}; arm length {r} m is assumed, not measured. -->
  <compiler angle="radian"/>
  <option timestep="0.001" gravity="0 0 -{G}"/>
  <worldbody>
    <light pos="0 -1 2"/>
    {hip_shell()}{''.join(bodies)}
  </worldbody>
  <actuator>
{chr(10).join(actuators)}
  </actuator>
</mujoco>
"""
open(args.out, "w").write(xml)
print("wrote", args.out)
