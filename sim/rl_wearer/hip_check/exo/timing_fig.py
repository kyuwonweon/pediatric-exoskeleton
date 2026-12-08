"""timing_fig.py: portfolio figure on TIMING (system python3). -> media/fig4_timing.png (+ printed numbers).
A: the user's phase estimator (LegPipeline replayed on the logged 50 Hz hip angles of frozen/S8_pipe_2) vs true phase from
   foot contact (own heel strike, 5% BW, linear between strikes); error stats over all 6 episodes, steady state (t > 3 s).
B: right hip, stride-averaged (heel strike to heel strike, t > 3 s): skeleton hip power with the exo worn, motor off
   (frozen/S8_pipe_0), and exo power with true timing (frozen/S8_ideal_2: reference phase clock, no lag) vs the real
   estimator + 70 ms bench lag (frozen/S8_pipe_2). Power = torque x hip angular velocity, + = adds energy to the leg."""
import sys, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
import os; sys.path.insert(0,os.path.join(os.path.dirname(os.path.abspath(__file__)),'../../../..','kinematic_control'))
from kinematic_control.ros.phase_controller_node import LegPipeline
from kinematic_control.torque_map import TorqueMap
from kinematic_control.estimation.phase_portrait.phase_portrait import load_lookup
QC,GC=(17,22),(6,9); G=np.linspace(0,100,201)
def load(n): z=np.load(f'frozen/S8_{n}.npz'); return z['data'],float(z['mass'])*9.81
def strikes(g,BW): hs=np.flatnonzero((g[1:]>.05*BW)&(g[:-1]<=.05*BW))+1; return np.array([i for i in hs if g[max(0,i-50):i].max()<.05*BW])
# ---- A: phase estimator
D,BW=load('pipe_2'); tm,lk=TorqueMap.load(peak_Nm=2.0),load_lookup(); err={0:[],1:[]}; strideT=[]; trace=None
for e in np.unique(D[:,0]):
    X=D[D[:,0]==e]; pipes=[LegPipeline('right',tm,lk),LegPipeline('left',tm,lk)]; qv=np.gradient(X[:,list(QC)],0.002,axis=0)
    for j in (0,1):
        hs=strikes(X[:,GC[j]],BW); strideT+=list(np.diff(hs)/500); rows=[]
        for k in range(0,len(X),10):
            r=pipes[j].step(k/500,float(np.degrees(X[k,QC[j]])),float(np.degrees(qv[k,j])))
            p=hs[hs<=k]; n=hs[hs>k]; tru=(k-p[-1])/(n[0]-p[-1]) if len(p) and len(n) else np.nan
            est=r[2] if r[3]>.5 else np.nan; rows.append((k/500,tru,est))
            if k/500>3 and np.isfinite(tru) and np.isfinite(est): err[j].append((est-tru+.5)%1-.5)
        if e==D[0,0] and j==0: trace=np.array(rows)
T=np.mean(strideT); eR,eL=np.array(err[0]),np.array(err[1]); eAll=np.r_[eR,eL]
print(f'stride {T:.3f} s; phase error (est-true) R mean {100*eR.mean():+.1f}% sd {100*eR.std():.1f}%  L mean {100*eL.mean():+.1f}% sd {100*eL.std():.1f}%')
print(f'  in ms: R {1000*T*eR.mean():+.0f}±{1000*T*eR.std():.0f}  L {1000*T*eL.mean():+.0f}±{1000*T*eL.std():.0f}  n={len(eR)},{len(eL)}')
# ---- B: stride-averaged power, right leg
def avg(n):
    D,BW=load(n); H,E=[],[]
    for e in np.unique(D[:,0]):
        X=D[D[:,0]==e]; w=np.gradient(X[:,QC[0]],0.002); hs=strikes(X[:,GC[0]],BW); hs=hs[hs>1500]
        for a,b in zip(hs[:-1],hs[1:]):
            if not 400<b-a<800: continue
            x=np.linspace(0,100,b-a); H.append(np.interp(G,x,X[a:b,2]*w[a:b])); E.append(np.interp(G,x,X[a:b,48]*w[a:b]))
    return np.mean(H,0),np.mean(E,0),len(H)
hum,_,n0=avg('pipe_0'); _,ei,n1=avg('ideal_2'); hp,ep,n2=avg('pipe_2')
def useful(ex): pos=np.clip(ex,0,None); return 100*pos[hum>0].sum()/pos.sum()
def peak(ex): return G[np.argmax(ex)]
lag=(peak(ep)-peak(ei))/100*T*1000
print(f'strides off/ideal/pipe {n0}/{n1}/{n2}; exo +power peak at {peak(ei):.1f}% ideal vs {peak(ep):.1f}% real (shift {lag:+.0f} ms); hip +power burst peak {G[np.argmax(hum)]:.1f}%')
print(f'exo positive work landing while the hip itself adds energy: ideal {useful(ei):.0f}%, real {useful(ep):.0f}%')
print(f'exo +work per stride (J): ideal {np.clip(ei,0,None).mean()*T:.2f}, real {np.clip(ep,0,None).mean()*T:.2f}')
# ---- figure
plt.rcParams.update({'font.size':12.5,'axes.spines.top':False,'axes.spines.right':False})
fig=plt.figure(figsize=(12.8,7.6),dpi=100); gs=fig.add_gridspec(2,3,height_ratios=[1,1.25],hspace=.5,wspace=.35)
a=fig.add_subplot(gs[0,:2]); h=fig.add_subplot(gs[0,2]); b=fig.add_subplot(gs[1,:])
m=(trace[:,0]>=4)&(trace[:,0]<=7.5)
a.plot(trace[m,0],100*trace[m,1],color='#999999',lw=2.5,ls='--',label='true phase (from foot contact)')
a.plot(trace[m,0],100*trace[m,2],color='#08519c',lw=2,label='phase estimator (hip angle only, 50 Hz)')
a.set_xlabel('time (s)'); a.set_ylabel('gait phase (%)'); a.set_ylim(-5,115); a.legend(frameon=False,fontsize=10.5,loc='upper left',ncol=2)
a.set_title('A  Phase estimator vs true gait phase (right leg)',loc='left',weight='bold')
ms=1000*T*eAll; h.hist(ms,bins=np.arange(-80,81,5),color='#08519c',alpha=.85)
h.axvline(0,color='k',lw=.8); h.set_xlabel('estimate − true (ms)'); h.set_ylabel('samples')
h.set_title(f'Error: {ms.mean():+.0f} ± {ms.std():.0f} ms',loc='left',weight='bold',fontsize=12)
b.fill_between(G,0,hum,where=hum>0,color='#fdd0a2',alpha=.7,lw=0,label='hip adds energy (skeleton, motor off)')
b.plot(G,hum,color='#a63603',lw=2,label='skeleton hip power')
b.set_ylabel('skeleton hip power (W)',color='#a63603'); b.set_xlabel('% stride (0 = right heel strike)'); b.set_xlim(0,100)
bx=b.twinx(); bx.spines['right'].set_visible(True)
bx.plot(G,ep,color='#1a7f37',lw=2.5,label='exo, estimated phase + 70 ms lag')
lim=np.abs(hum).max()*1.15; r=np.abs(ep).max()*1.15; b.set_ylim(-lim,lim); bx.set_ylim(-r,r); bx.set_ylabel('exo power (W)',color='#1a7f37')
b.axhline(0,color='k',lw=.6)
l1,n1_=b.get_legend_handles_labels(); l2,n2_=bx.get_legend_handles_labels(); b.legend(l1+l2,n1_+n2_,frameon=False,fontsize=10.5,loc='lower left',ncol=2)
b.set_title(f'B  When the 2 Nm assist lands: {useful(ep):.0f}% of the exo\'s work arrives while the hip is adding energy',loc='left',weight='bold',fontsize=12)
fig.savefig('media/fig4_timing.png',bbox_inches='tight'); print('saved media/fig4_timing.png')
