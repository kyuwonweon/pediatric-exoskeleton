"""power_strip.py OUT.mp4 [RUN=pipe_2]: 1280x240, 50 fps, 10 s strip for video7 (exo motor off | phase control 2 Nm).
Left: live RIGHT hip power of the skeleton (own torque x hip angular velocity; + = hip adds energy) for both runs, plus the
exo's power. Right: positive hip energy the skeleton has put in since t=0 for each run, and the difference.
Runs are time-synced (heel strikes within 2 ms). Run with system python3 (/usr/bin/python3)."""
import sys,subprocess,numpy as np,matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
def load(n): D=np.load(f'frozen/S8_{n}.npz')['data']; return D[D[:,0]==D[0,0]]
RUN=sys.argv[2] if len(sys.argv)>2 else 'pipe_2'; PK=RUN.split('_')[1]
A,B=load('pipe_0'),load(RUN); n=min(len(A),len(B)); t=np.arange(n)/500
w=lambda X:np.gradient(X[:n,17],0.002)
pA=A[:n,2]*w(A); pB=B[:n,2]*w(B); pE=B[:n,48]*w(B)
eA=np.cumsum(np.clip(pA,0,None))*0.002; eB=np.cumsum(np.clip(pB,0,None))*0.002
OFF,ON,EXO='#b42318','#08519c','#1a7f37'
fig=plt.figure(figsize=(12.8,2.4),dpi=100); ax=fig.add_axes([0.06,0.2,0.56,0.6]); bx=fig.add_axes([0.73,0.2,0.25,0.6])
ff=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgba','-s','1280x240','-r','50','-i','-','-pix_fmt','yuv420p','-c:v','libx264',sys.argv[1]],stdin=subprocess.PIPE)
for k in range(500):
    i=min(k*10,n-1); now=t[i]; ax.cla(); bx.cla(); s=slice(0,i+1)
    ax.plot(t[s],pA[s],color=OFF,lw=2.2,label='skeleton, exo motor off')
    ax.plot(t[s],pB[s],color=ON,lw=1.6,label=f'skeleton, phase control {PK} Nm')
    ax.plot(t[s],pE[s],color=EXO,lw=2,label='exo')
    ax.set_xlim(now-3,now+.05); ax.set_ylim(-130,300); ax.axhline(0,color='k',lw=.6); ax.axvline(now,color='k',lw=.8)
    ax.spines[['top','right']].set_visible(False); ax.set_xlabel('time (s)',fontsize=10); ax.set_ylabel('hip power (W)',fontsize=10)
    ax.legend(frameon=False,fontsize=9.5,loc='upper left',ncol=3,columnspacing=1.2,handlelength=1.5)
    ax.set_title('Right hip power (+ = hip pushing energy in)',fontsize=12,weight='bold',loc='left')
    bx.barh([1,0],[eA[i],eB[i]],color=[OFF,ON],height=.6); bx.set_xlim(0,eA[-1]*1.05); bx.set_yticks([1,0],['motor off',f'phase\ncontrol {PK} Nm'],fontsize=10)
    for y,v in ((1,eA[i]),(0,eB[i])): bx.text(v*0.02+1,y,f'{v:.0f} J',va='center',ha='left',color='white',fontsize=11,weight='bold')
    bx.spines[['top','right']].set_visible(False); bx.set_xlabel('energy (J)',fontsize=10)
    bx.set_title(f'Hip energy put in so far   saved {eA[i]-eB[i]:+.1f} J',fontsize=11.5,weight='bold',loc='left')
    fig.canvas.draw(); ff.stdin.write(np.asarray(fig.canvas.buffer_rgba()).tobytes())
ff.stdin.close(); ff.wait(); print('power strip done', eA[-1], eB[-1], np.abs(pA).max(), np.abs(pE).max())
