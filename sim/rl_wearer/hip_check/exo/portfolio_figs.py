"""portfolio_figs.py (system python3): two plain-language figures for the portfolio.
media/fig5_sim_vs_reznick.png : does the simulated walker (rez_S8, no exo, frozen/S8_none_0) produce human joint torques?
    right leg, stride-averaged, vs Reznick et al. 2021 subject AB01 measured (mean +- sd over strides). Same maths/signs as
    rez/judge.py (knee sign flipped, torque / model mass).
media/fig6_timing_plain.png : (top) estimated vs true gait phase; (bottom) WHEN the exo pushes vs when the hip pushes,
    each scaled to its own peak (hip = skeleton, exo worn motor off; exo = real controller 2 Nm and ideal timing)."""
import sys, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
import os; sys.path.insert(0,os.path.join(os.path.dirname(os.path.abspath(__file__)),'../../../..','kinematic_control'))
plt.rcParams.update({'font.size':13,'axes.spines.top':False,'axes.spines.right':False})
G=np.linspace(0,100,201)
def strides(n,f=0):
    z=np.load(f'frozen/S8_{n}.npz'); D=z['data']; Ms=float(z['mass']); BW=Ms*9.81; out=[]
    for e in np.unique(D[:,0]):
        X=D[D[:,0]==e]; g=X[:,4+3*f+2]; hs=np.flatnonzero((g[1:]>.05*BW)&(g[:-1]<=.05*BW))+1; hs=[i for i in hs if i>1500 and g[max(0,i-50):i].max()<.05*BW]
        out+=[(X[a:b]) for a,b in zip(hs[:-1],hs[1:]) if 400<b-a<800]
    return out,Ms
def avg(S,fn): return np.mean([np.interp(G,np.linspace(0,100,len(X)),fn(X)) for X in S],0)
# ---------------- fig 5: sim vs Reznick
Z=np.load('../rez/ab01.npz')
def ref(key):
    m=Z[key][:,0]; hs=Z['hsR'].astype(int); X=[m[a:a+116] for a in hs if a+116<len(m) and not np.isnan(m[a:a+116]).any()]
    A=np.array([np.interp(G,np.linspace(0,100,116),x) for x in X]); return A.mean(0),A.std(0),len(A)
S,Ms=strides('none_0')
sim={'Hip':avg(S,lambda X:X[:,2]/Ms),'Knee':avg(S,lambda X:-X[:,44]/Ms),'Ankle':avg(S,lambda X:X[:,46]/Ms)}
fig,ax=plt.subplots(1,3,figsize=(13.5,4.4),dpi=100)
for a,j in zip(ax,['Hip','Knee','Ankle']):
    m,s,n=ref(f'jointMoments_{j}Moment_R'); y=sim[j]; r=np.corrcoef(m,y)[0,1]; rms=np.sqrt(((m-y)**2).mean())
    a.fill_between(G,m-s,m+s,color='#bbbbbb',alpha=.6,lw=0,label='real person ±1 SD'); a.plot(G,m,color='black',lw=2,label='real person (measured)')
    a.plot(G,y,color='#08519c',lw=2.5,label='simulated walker'); a.axhline(0,color='k',lw=.5); a.set_xlim(0,100)
    a.set_title(f'{j}   (r = {r:.2f}, error {rms:.2f} Nm/kg)',fontsize=12.5,weight='bold',loc='left'); a.set_xlabel('% of stride (0 = heel strike)')
    print(j,'r',round(r,3),'rmse',round(rms,3),'strides ref',n,'sim',len(S))
ax[0].set_ylabel('joint torque (Nm per kg body mass)'); ax[0].legend(frameon=False,fontsize=10.5,loc='upper left')
fig.suptitle('Does the simulated walker use its joints like a real person?  Right leg, walking 1.25 m/s',fontsize=14,weight='bold',x=.01,ha='left')
fig.tight_layout(); fig.savefig('media/fig5_sim_vs_reznick.png'); plt.close(fig)
# ---------------- fig 6: timing, plain
from kinematic_control.ros.phase_controller_node import LegPipeline
from kinematic_control.torque_map import TorqueMap
from kinematic_control.estimation.phase_portrait.phase_portrait import load_lookup
z=np.load('frozen/S8_pipe_2.npz'); D=z['data']; BW=float(z['mass'])*9.81; X=D[D[:,0]==D[0,0]]
g=X[:,6]; hs=np.flatnonzero((g[1:]>.05*BW)&(g[:-1]<=.05*BW))+1; hs=np.array([i for i in hs if g[max(0,i-50):i].max()<.05*BW])
p=LegPipeline('right',TorqueMap.load(peak_Nm=2.0),load_lookup()); qv=np.gradient(X[:,17],0.002); tr=[]
for k in range(0,len(X),10):
    r=p.step(k/500,float(np.degrees(X[k,17])),float(np.degrees(qv[k]))); a=hs[hs<=k]; b=hs[hs>k]
    tr.append((k/500,(k-a[-1])/(b[0]-a[-1]) if len(a) and len(b) else np.nan, r[2] if r[3]>.5 else np.nan))
tr=np.array(tr)
Soff,_=strides('pipe_0'); Son,_=strides('pipe_2'); Sid,_=strides('ideal_2'); T=np.mean([len(x) for x in Son])/500
hip=avg(Soff,lambda X:X[:,2]); ex=avg(Son,lambda X:X[:,48]); exi=avg(Sid,lambda X:X[:,48])
pk=lambda y:G[np.argmax(y)]; dms=(pk(ex)-pk(hip))/100*T*1000
print('peaks hip/real/ideal %',pk(hip),pk(ex),pk(exi),'real-hip ms',round(dms),'ideal-hip ms',round((pk(exi)-pk(hip))/100*T*1000))
fig,ax=plt.subplots(2,1,figsize=(12.8,8.2),dpi=100,gridspec_kw={'height_ratios':[1,1.5],'hspace':.55})
m=(tr[:,0]>=4)&(tr[:,0]<=7.5); a=ax[0]
a.plot(tr[m,0],100*tr[m,1],color='#999999',lw=3,ls='--',label='true (from when the foot hits the ground)')
a.plot(tr[m,0],100*tr[m,2],color='#08519c',lw=2.2,label='estimated by the exo (hip angle sensor only)')
a.set_ylim(-5,120); a.set_ylabel('progress through\nthe stride (%)'); a.set_xlabel('time (s)'); a.legend(frameon=False,fontsize=11,loc='upper left',ncol=2)
a.set_title('1.  The exo tracks where the leg is in each stride (about 30 ms early)',fontsize=14,weight='bold',loc='left')
a=ax[1]; Do=np.load('frozen/S8_pipe_0.npz')['data']; Xo=D0=Do[Do[:,0]==Do[0,0]]; tt=np.arange(len(X))/500; w=(tt>=4)&(tt<=7.5)
hn=Xo[:len(X),2]/hip.max(); en=X[:,48]/ex.max()
a.fill_between(tt[w],0,hn[w],where=hn[w]>0,color='#fdd0a2',lw=0); a.plot(tt[w],hn[w],color='#a63603',lw=2.5,label=f'walker hip torque (peak {hip.max():.0f} Nm)')
a.plot(tt[w],en[w],color='#1a7f37',lw=3,label=f'exo, real controller (peak {ex.max():.1f} Nm)')
a.axhline(0,color='k',lw=.6); a.set_xlim(ax[0].get_xlim()); a.set_ylim(-1.3,1.45); a.set_ylabel('push forward (+) / back (−)\nscaled to each peak'); a.set_xlabel('time (s)')
lags=[]
for h0,h1 in zip(hs[:-1],hs[1:]):
    if not (3.4<=h0/500 and h1/500<=8.2): continue
    k0=h0+int(.3*(h1-h0)); k1=h0+int(.75*(h1-h0)); ph=k0+np.argmax(hn[k0:k1]); pe=k0+np.argmax(en[k0:k1])
    if not 4<=ph/500<=7.45: continue
    lags.append((pe-ph)*2)
    a.annotate('',xy=(pe/500,1.2),xytext=(ph/500,1.2),arrowprops=dict(arrowstyle='->',color='k',lw=1.5)); a.text((ph+pe)/1000,1.27,f'{(pe-ph)*2} ms',ha='center',fontsize=11,weight='bold')
for h in hs:
    if 4<=h/500<=7.5: a.axvline(h/500,color='#888888',lw=1,ls=':'); a.text(h/500+.02,-1.22,'heel strike',fontsize=10,color='#555555')
print('per-stride lags ms',lags)
a.legend(frameon=False,fontsize=11,loc='upper left',bbox_to_anchor=(0,-0.2),ncol=2)
a.set_title(f'2.  The exo pushes when the hip pushes, every stride, about {dms:.0f} ms late',fontsize=14,weight='bold',loc='left')
fig.savefig('media/fig6_timing_plain.png',bbox_inches='tight'); print('saved')
