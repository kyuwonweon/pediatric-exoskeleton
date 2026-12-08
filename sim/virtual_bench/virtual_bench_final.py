"""Final virtual bench: dose-response, timing, wrong-timing control, lag sensitivity; per-person values + bootstrap CI.
Baselines: no exo at all (biological) and exo worn but motor off."""
import sys,numpy as np,h5py
sys.argv=sys.argv[:1]
import virtual_bench as vb, virtual_bench2 as v2
sys.path.insert(0,str(vb.ROOT/'kinematic_control'))
from kinematic_control.estimation.phase_portrait.phase_portrait import PhasePortrait,load_lookup
from kinematic_control.torque_map import TorqueMap
from kinematic_control.safety import make_leg_safety,rate_for_peak
mods=(PhasePortrait,TorqueMap,load_lookup,make_leg_safety)
V=[]   # name, peak, shift, lag
for p in(.5,1.,1.5,2.,3.,4.):
    for s in(0.,.05): V.append((f'{p:g}Nm s{int(100*s)}',p,s,.07))
V+=[('2Nm s50 (wrong timing)',2.,.5,.07),('2Nm s25',2.,.25,.07)]+[(f'2Nm s5 lag{int(1000*l)}',2.,.05,l) for l in(.05,.06,.08,.10)]+[(f'2Nm s0 lag{int(1000*l)}',2.,0.,l) for l in(.05,.06,.08,.10)]
rows=[]
with h5py.File(vb.REZNICK) as f:
    for si,s in enumerate(vb.SUBJECTS):
        for sk,v in vb.SPEEDS.items():
            try: hip,mom,T=vb.load_trial(f,s,sk)
            except KeyError: continue
            if len(T)<10: continue
            t,ang,mk,ph=vb.glue(hip,mom,T); q,qd,qdd=vb.smooth_derivs(ang); arm,_=vb.arm_torque(q,qd,qdd); M=mk*vb.MASS[si]; keep=t>vb.SKIP_S
            m=vb.metrics(M,-arm,qd,ph,keep); m.update(name='off',subject=s,speed=v,fault=False,motor_peak=0.,arm_rms=float(np.sqrt(np.mean(arm[keep]**2)))); rows.append(m)
            for name,p,sh,lag in V:
                vb.LAG_S=lag; rate=min(20.,10*p); tm,fa=v2.run_variant(ang,mods,p,sh,None,max(2.,p),rate if p<=2 else 10*p)
                m=vb.metrics(M,tm-arm,qd,ph,keep); m.update(name=name,subject=s,speed=v,fault=fa,motor_peak=float(abs(tm[keep]).max())); rows.append(m)
        print(s,flush=True)
np.save(vb.HERE/'results'/'rows_final.npy',rows,allow_pickle=True)
rng=np.random.default_rng(0); S=vb.SUBJECTS; L=[]
def per(n,k='pos_work_change_%'): return np.array([np.mean([r[k] for r in rows if r['name']==n and r['subject']==s]) for s in S])
off=per('off')
for n in['off']+[v[0] for v in V]:
    x=per(n); b=[x[rng.integers(0,10,10)].mean() for _ in range(5000)]; d=x-off
    sel=[r for r in rows if r['name']==n]
    L.append(f"{n:24s} vs none {x.mean():+.2f}% [{np.percentile(b,2.5):+.2f},{np.percentile(b,97.5):+.2f}] people<0: {(x<0).sum()}/10 worst {x.max():+.2f} | vs motor-off {d.mean():+.2f} | rms moment {per(n,'rms_moment_change_%').mean():+.2f}% | exo+ {per(n,'exo_pos_J').mean():.2f} exo- {per(n,'exo_neg_J').mean():.2f} J | same sign {per(n,'same_sign_as_bio_%').mean():.0f}% | motor peak {np.mean([r['motor_peak'] for r in sel]):.2f} | faults {sum(r['fault'] for r in sel)}/{len(sel)} | n {len(sel)}")
for v in(.8,1.,1.2):
    for n in('off','0.5Nm s0','2Nm s0','2Nm s5'): L.append(f"speed {v} {n:10s} {np.mean([r['pos_work_change_%'] for r in rows if r['name']==n and r['speed']==v]):+.2f}%")
L.append('per person 2Nm s0 '+' '.join(f'{s}:{a:+.1f}' for s,a in zip(S,per('2Nm s0')))); L.append('per person 2Nm s5 '+' '.join(f'{s}:{a:+.1f}' for s,a in zip(S,per('2Nm s5'))))
open(vb.HERE/'results'/'summary_final.txt','w').write('\n'.join(L)+'\n'); print('\n'.join(L))
