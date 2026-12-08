import sys, numpy as np, pandas as pd
d = pd.read_csv(sys.argv[1])
d = d[(d.run == 1) & (d.Kpv > 0)].reset_index(drop=True)
t = (d.board_ms - d.board_ms[0]) / 1000
vref = np.gradient(d.theta_des, t)
vpos = np.gradient(d.pos, t)
def r2(y, p): return 1 - np.var(y - p) / np.var(y)
y = d.tau_des.values
for name, v in [("drive vel", d.vel.values), ("diff(pos)", vpos)]:
    for lag in range(-3, 4):  # shift tau vs signals by lag samples (20 ms each)
        ys = np.roll(y, lag)[5:-5]
        e = (d.theta_des - d.pos).values[5:-5]; vv = v[5:-5]; vr = vref[5:-5]
        pA = 0.1 * e - 0.01 * vv
        pB = 0.1 * e + 0.01 * (vr - vv)
        print("%-9s lag %+d: K*e-B*v R2=%.3f   K*e+B*(vref-v) R2=%.3f" % (name, lag, r2(ys, pA), r2(ys, pB)))
