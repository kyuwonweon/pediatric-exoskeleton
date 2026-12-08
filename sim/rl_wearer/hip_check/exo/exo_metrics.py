"""exo_metrics.py OUT.npz NAME=roll.npz ...: per-stride hip numbers for each exo condition (first NAME = baseline, no exo).
Human hip torque = net of the skeleton (actuator + passive + joint limit), excludes the exo. Motor = actuator only.
Positive work per stride = integral of max(tau*omega, 0). Strides from own-foot heel strike (5% BW), first 1 s of each
episode skipped and also the controller warm-up (first 3 s) so the estimator has locked on."""
import sys, numpy as np
G=np.arange(101); HIPQ=(17,22)   # columns of hip_flexion_r/l qpos in the rows (10 + qpos index 7 / 12)
res={}
for arg in sys.argv[2:]:
    name,path=arg.split('='); z=np.load(path); D=z['data']; Ms=float(z['mass']); BW=Ms*9.81; R={}
    for f,s in enumerate('RL'):
        C={k:[] for k in('hum','mot','exo','w_hum','w_mot','w_exo_pos','w_exo_neg','w_hum_neg')}
        for e in np.unique(D[:,0]):
            X=D[D[:,0]==e]; g=X[:,4+3*f+2]; q=X[:,HIPQ[f]]; w=np.gradient(q,0.002)
            hs=np.flatnonzero((g[1:]>.05*BW)&(g[:-1]<=.05*BW))+1; hs=[i for i in hs if i>1500 and g[max(0,i-50):i].max()<.05*BW]
            for a,b in zip(hs[:-1],hs[1:]):
                if not 400<b-a<800: continue
                x=np.linspace(0,100,b-a); hum=X[a:b,2+f]; mot=X[a:b,50+f]; exo=X[a:b,48+f]; ww=w[a:b]
                C['hum'].append(np.interp(G,x,hum)/Ms); C['mot'].append(np.interp(G,x,mot)/Ms); C['exo'].append(np.interp(G,x,exo))
                p=hum*ww; C['w_hum'].append(np.clip(p,0,None).sum()*0.002); C['w_hum_neg'].append(np.clip(p,None,0).sum()*0.002)
                C['w_mot'].append(np.clip(mot*ww,0,None).sum()*0.002)
                pe=exo*ww; C['w_exo_pos'].append(np.clip(pe,0,None).sum()*0.002); C['w_exo_neg'].append(np.clip(pe,None,0).sum()*0.002)
        R[s]={k:np.array(v) for k,v in C.items()}
    res[name]=R
base=list(res)[0]
print(f'{"condition":14s} side n   +work hum J  vs none   +work motor J vs none   -work hum J   exo +/- J    rms hum Nm/kg')
for name,R in res.items():
    for s in 'RL':
        r=R[s]; b=res[base][s]; d=lambda k:100*(r[k].mean()/b[k].mean()-1)
        print(f'{name:14s} {s}  {len(r["w_hum"]):3d}  {r["w_hum"].mean():6.2f}±{r["w_hum"].std():.2f}  {d("w_hum"):+6.1f}%   {r["w_mot"].mean():6.2f}  {d("w_mot"):+6.1f}%   {r["w_hum_neg"].mean():6.2f}   {r["w_exo_pos"].mean():+.2f}/{r["w_exo_neg"].mean():+.2f}   {np.sqrt((r["hum"]**2).mean()):.3f}')
np.savez(sys.argv[1],**{f'{n}_{s}_{k}':v for n,R in res.items() for s in R for k,v in R[s].items()},names=np.array(list(res)))
