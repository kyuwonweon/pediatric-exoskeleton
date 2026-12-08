"""figures.py: fig1 hip torque over the stride, fig2 dose-response bars, fig3 controller tracking -> media/*.png (1280x720)."""
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
F=np.load('frozen/metrics_S8.npz'); A=np.load('adapt/metrics_A.npz'); M=float(np.load('frozen/S8_none_0.npz')['mass']); G=np.arange(101)
plt.rcParams.update({'font.size':13,'axes.spines.top':False,'axes.spines.right':False})
C={'none':'#444444','motor_off':'#999999','0.5Nm':'#9ecae1','1Nm':'#4292c6','2Nm':'#08519c'}
LBL={'none':'no exo','motor_off':'exo worn, motor off','0.5Nm':'0.5 Nm','1Nm':'1 Nm','2Nm':'2 Nm'}
# fig 1
fig,ax=plt.subplots(2,2,figsize=(12.8,7.2),dpi=100,sharex=True,gridspec_kw={'height_ratios':[1.3,1]})
for j,s in enumerate('RL'):
    base=F[f'none_{s}_hum'].mean(0)*M
    for n in C:
        h=F[f'{n}_{s}_hum'].mean(0)*M; ax[0,j].plot(G,h,color=C[n],lw=2 if n in('none','2Nm') else 1.3,label=LBL[n])
        if n!='none': ax[1,j].plot(G,h-base,color=C[n],lw=2 if n=='2Nm' else 1.3)
    e=F[f'2Nm_{s}_exo'].mean(0); ax[1,j].fill_between(G,0,e,color='#31a354',alpha=.25,label='exo torque (2 Nm setting)')
    ax[0,j].axhline(0,color='k',lw=.5); ax[1,j].axhline(0,color='k',lw=.5)
    ax[0,j].set_title(('Right' if s=='R' else 'Left')+' hip'); ax[1,j].set_xlabel('% stride (0 = heel strike)')
ax[0,0].set_ylabel('skeleton hip torque (Nm)\n+ flexion'); ax[1,0].set_ylabel('change vs no exo (Nm)')
ax[0,0].legend(frameon=False,fontsize=10,loc='upper left'); ax[1,0].legend(frameon=False,fontsize=10,loc='lower left')
fig.tight_layout(); fig.savefig('media/fig1_hip_torque.png'); plt.close(fig)
# fig 2
pct=lambda Z,n,b,s:100*(Z[f'{n}_{s}_w_hum'].mean()/Z[f'{b}_{s}_w_hum'].mean()-1)
conds=['motor_off','0.5Nm','1Nm','2Nm']; bench={'motor_off':1.81,'0.5Nm':0.89,'1Nm':-0.03,'2Nm':-1.86}
fig,ax=plt.subplots(figsize=(12.8,7.2),dpi=100); x=np.arange(len(conds)); w=.26
for k,(s,col) in enumerate((('R','#08519c'),('L','#6baed6'))):
    v=[pct(F,n,'none',s) for n in conds]; b=ax.bar(x+(k-1)*w,v,w,color=col,label=f'simulation, {"right" if s=="R" else "left"} hip')
    ax.bar_label(b,fmt='%+.1f',fontsize=11,padding=2)
b=ax.bar(x+w,[bench[n] for n in conds],w,color='#bdbdbd',label='virtual bench (10 people, earlier)'); ax.bar_label(b,fmt='%+.1f',fontsize=11,padding=2)
xa=len(conds)+.6
for k,(s,col) in enumerate((('R','#08519c'),('L','#6baed6'))):
    v=pct(A,'adapt_2Nm','adapt_none',s); bb=ax.bar(xa+(k-.5)*w,v,w,color=col,hatch='//',edgecolor='white'); ax.bar_label(bb,fmt='%+.1f',fontsize=11,padding=2)
ax.set_xticks(list(x)+[xa]); ax.set_xticklabels(['exo worn,\nmotor off','0.5 Nm','1 Nm','2 Nm','2 Nm after\nadaptation'])
ax.axhline(0,color='k',lw=.8); ax.set_ylabel('change in skeleton hip positive work\nper stride vs no exo (%)'); ax.legend(frameon=False,loc='upper right')
fig.tight_layout(); fig.savefig('media/fig2_dose_response.png'); plt.close(fig)
# fig 3
P=np.load('media/phase_S8_2Nm.npz')['rows']; D=np.load('frozen/S8_pipe_2.npz')['data']; X=D[D[:,0]==D[0,0]]; t=np.arange(len(X))/500
fig,ax=plt.subplots(3,1,figsize=(12.8,7.2),dpi=100,sharex=True)
for s,c,a,col in (('right',1,17,'#08519c'),('left',5,22,'#e6550d')):
    ax[0].plot(t,np.degrees(X[:,a]),color=col,label=s); ph=P[:,c+1].copy(); ph[P[:,c+2]<.5]=np.nan; ax[1].plot(P[:,0],ph,color=col,lw=1.5)
    ax[2].plot(t,X[:,48 if s=='right' else 49],color=col)
ax[0].set_ylabel('hip angle (deg)\n+ flexion'); ax[1].set_ylabel('estimated\ngait phase'); ax[2].set_ylabel('exo torque (Nm)\n+ flexion')
ax[0].legend(frameon=False,ncol=2,loc='upper right'); ax[2].axhline(0,color='k',lw=.5); ax[2].set_xlabel('time (s)')
t_on=P[np.argmax(P[:,3]>.5),0]; [a.axvspan(0,t_on,color='#eeeeee',zorder=0) for a in ax]; ax[1].text(t_on/2,.5,'estimator\nwarming up',ha='center',va='center',fontsize=11,color='#666666')
ax[2].set_xlim(0,8); fig.tight_layout(); fig.savefig('media/fig3_controller.png'); plt.close(fig)
print('t_on',t_on)
