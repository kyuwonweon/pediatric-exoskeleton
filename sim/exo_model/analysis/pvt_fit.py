import sys, numpy as np, pandas as pd
from scipy.optimize import least_squares
d = pd.read_csv(sys.argv[1]); d = d[d.run == 1].reset_index(drop=True)
t = (d.board_ms - d.board_ms[0]).values / 1000; th = d.theta_des.values; st = d.state.values
sw = np.where(np.diff(st) != 0)[0] + 1
shapes = {"quintic": lambda s: 10*s**3 - 15*s**4 + 6*s**5, "cubic": lambda s: 3*s**2 - 2*s**3}
def prof(tt, t0, T, a, b, f):
    s = np.clip((tt - t0) / T, 0, 1); return a + (b - a) * f(s)
rows = []
for n, i in enumerate(sw[:-1]):
    a, b = th[i - 1], d.q_des[i]
    m = (t > t[i] - 0.3) & (t < t[sw[n + 1]])
    best = {}
    for name, f in shapes.items():
        r = least_squares(lambda p: prof(t[m], p[0], p[1], a, b, f) - th[m], [t[i], 1.0], bounds=([t[i]-0.5, 0.3], [t[i]+1.5, 2.0]))
        best[name] = (r.x[0], r.x[1], np.sqrt(np.mean(r.fun**2)))
    rows.append((t[i], st[i], *best["quintic"], *best["cubic"]))
R = np.array(rows)
print(" switch st | quintic t0  T  rmse | cubic t0  T  rmse | start-switch  start-prevEnd(quintic)")
for k, r in enumerate(R[:12]):
    pe = R[k-1, 2] + R[k-1, 3] if k else np.nan
    print("%7.2f %d | %6.2f %5.2f %5.2f | %6.2f %5.2f %5.2f | %6.2f %6.2f" % (r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[2]-r[0], r[2]-pe))
for name, c in (("quintic", 2), ("cubic", 5)):
    print(name, "median T %.3f  rmse %.2f" % (np.median(R[:, c+1]), np.median(R[:, c+2])))
pe = R[:-1, 2] + R[:-1, 3]; gap = R[1:, 2] - np.maximum(R[1:, 0], pe)
print("start - max(switch, prevEnd): median %.3f, range %.3f..%.3f" % (np.median(gap), gap.min(), gap.max()))
