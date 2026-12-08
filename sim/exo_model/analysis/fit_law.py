import sys, numpy as np, pandas as pd
d = pd.read_csv(sys.argv[1])
print("samples", len(d), "duration %.1fs" % (d.host_time.iloc[-1]-d.host_time.iloc[0]),
      "dt_board median %.1f ms" % np.median(np.diff(d.board_ms)))
print("run frac", d.run.mean(), "K", d.K.unique(), "B", d.B.unique(), "dt", d.dt.unique())
print("q_des per state", d.groupby("state").q_des.unique().to_dict())
r = d[(d.run == 1) & (d.Kpv > 0)].copy()
e = r.theta_des - r.pos
# candidate laws for tau_des
X1 = np.c_[e, r.vel]                                   # K*e + c*vel  (free coefficients)
c, *_ = np.linalg.lstsq(X1, r.tau_des, rcond=None)
pred = X1 @ c
r2 = 1 - np.var(r.tau_des - pred) / np.var(r.tau_des)
print("fit tau_des = a*e[deg] + b*vel[deg/s]: a=%.4f b=%.5f R2=%.4f" % (c[0], c[1], r2))
p2 = r.K * e - r.B * r.vel
print("model K*e - B*vel: R2=%.4f, max|err|=%.3f" % (1 - np.var(r.tau_des - p2) / np.var(r.tau_des), np.abs(r.tau_des - p2).max()))
print("tau_des range %.2f..%.2f, |e| max %.1f deg" % (r.tau_des.min(), r.tau_des.max(), e.abs().max()))
# current vs torque
cc = np.polyfit(r.tau_des, r.current, 1); print("current = %.3f*tau_des + %.3f" % tuple(cc))
ca = np.polyfit(r.tau_des, r.tau_act, 1); print("tau_act = %.3f*tau_des + %.3f" % tuple(ca))
# reference shape after each state switch
sw = np.where(np.diff(r.state.values) != 0)[0] + 1
print("switches", len(sw))
for i in sw[:3]:
    seg = r.iloc[i - 2:i + 60]
    t = (seg.board_ms - r.board_ms.iloc[i]) / 1000
    print(" switch to state", r.state.iloc[i], "q_des", r.q_des.iloc[i])
    for k in range(0, len(seg), 6):
        print("   t=%.2f theta_des=%.1f pos=%.1f tau=%.3f" % (t.iloc[k], seg.theta_des.iloc[k], seg.pos.iloc[k], seg.tau_des.iloc[k]))
