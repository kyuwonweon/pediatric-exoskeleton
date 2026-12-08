import sys, numpy as np, h5py
sys.path.insert(0, '.')
import virtual_bench as vb
kc = vb.import_kc(sys.argv[1])
res = {d: [] for d in (0, 50, 100, 150, 200)}
comp = []
with h5py.File(vb.REZNICK) as f:
    for si, s in enumerate(vb.SUBJECTS):
        try: hip, mom, T = vb.load_trial(f, s, "s1")
        except KeyError: continue
        t, ang, mk, ph = vb.glue(hip, mom, T)
        q, qd, qdd = vb.smooth_derivs(ang)
        arm, _ = vb.arm_torque(q, qd, qdd)
        M = mk * vb.MASS[si]; keep = t > vb.SKIP_S
        ideal = vb.ideal_torque(ph, 2.0, kc)
        for d in res:
            n = int(d * vb.FS / 1000)
            tm = np.concatenate([np.zeros(n), ideal[:len(ideal) - n]])
            res[d].append(vb.metrics(M, tm - arm, qd, ph, keep)["pos_work_change_%"])
        # real 2 Nm controller + perfect arm compensation (motor also supplies arm torque)
        tm, _ = vb.run_controller(ang, 2.0, kc)
        comp.append(vb.metrics(M, tm, qd, ph, keep)["pos_work_change_%"])
for d, v in res.items(): print(f"ideal 2 Nm delayed {d:3d} ms: human +work change {np.mean(v):+.2f}%")
print(f"real 2 Nm + perfect arm compensation: {np.mean(comp):+.2f}%")
