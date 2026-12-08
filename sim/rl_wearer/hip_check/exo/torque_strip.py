"""torque_strip.py OUT.mp4: 1280x240, 50 fps, 10 s strip for video4. One panel under each walker (640 px each):
left = no exo, right = exo + phase controller 2 Nm. Both show the skeleton's own RIGHT hip torque (net: actuator+passive+limit,
same scale); the exo panel also shows the exo torque on its own axis (green, right side). Trailing 3 s window.
Per-stride +work numbers from frozen/metrics_S8.npz (right leg, 30 strides)."""
import sys,subprocess,numpy as np,matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
def load(n): D=np.load(f'frozen/S8_{n}.npz')['data']; return D[D[:,0]==D[0,0]]
A,B=load('none_0'),load('pipe_2'); t=np.arange(len(A))/500
F=np.load('frozen/metrics_S8.npz'); wn,we=F['none_R_w_hum'].mean(),F['2Nm_R_w_hum'].mean()
fig=plt.figure(figsize=(12.8,2.4),dpi=100)
a0=fig.add_axes([0.06,0.2,0.38,0.6]); a1=fig.add_axes([0.56,0.2,0.36,0.6]); a1x=a1.twinx()
fig.add_artist(plt.Line2D([0.5]*2,[0.03,0.97],color='#cccccc',lw=1))
ff=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgba','-s','1280x240','-r','50','-i','-','-pix_fmt','yuv420p','-c:v','libx264',sys.argv[1]],stdin=subprocess.PIPE)
HUM='#08519c'; EXO='#1a7f37'
for k in range(500):
    i=min(k*10,len(t)-1); now=t[i]; m=slice(0,i+1)
    for a in (a0,a1,a1x): a.cla()
    a0.plot(t[m],A[m,2],color=HUM,lw=2); a1.plot(t[m],B[m,2],color=HUM,lw=2); a1x.plot(t[m],B[m,48],color=EXO,lw=2.2)
    for a in (a0,a1):
        a.set_xlim(now-3,now+.05); a.set_ylim(-95,95); a.axhline(0,color='k',lw=.5); a.axvline(now,color='k',lw=.8)
        a.spines[['top','right']].set_visible(False); a.set_xlabel('time (s)',fontsize=10); a.set_ylabel('skeleton hip (Nm)',fontsize=10,color=HUM)
    a1x.set_xlim(now-3,now+.05); a1x.set_ylim(-1.6,1.6); a1x.set_ylabel('exo (Nm)',fontsize=10,color=EXO); a1x.tick_params(axis='y',colors=EXO)
    a1x.spines[['top','left']].set_visible(False); a1x.spines['right'].set_color(EXO)
    a0.set_title(f'No exo: right hip torque   (+work {wn:.1f} J/stride)',fontsize=11.5,weight='bold',loc='left')
    a1.set_title(f'Exo 2 Nm: right hip + exo   (+work {we:.1f} J/stride, {100*(we/wn-1):+.1f}%)',fontsize=11.5,weight='bold',loc='left')
    fig.canvas.draw(); ff.stdin.write(np.asarray(fig.canvas.buffer_rgba()).tobytes())
ff.stdin.close(); ff.wait(); print('strip done',wn,we)
