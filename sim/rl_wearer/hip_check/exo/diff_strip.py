"""diff_strip.py OUT.mp4 [BASE=none_0|pipe_0]: 1280x240, 50 fps, 10 s strip for video5. Live difference of the skeleton's own RIGHT hip torque
(exo 2 Nm run minus no-exo run, same time sample; the two runs' heel strikes agree within 2 ms) with the exo torque on the
same axis. Below zero = skeleton makes less flexion torque with the exo. Trailing 3 s window. Run with system python3."""
import sys,subprocess,numpy as np,matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
def load(n): D=np.load(f'frozen/S8_{n}.npz')['data']; return D[D[:,0]==D[0,0]]
BASE=sys.argv[2] if len(sys.argv)>2 else 'none_0'; BN={'none_0':'none','pipe_0':'motor_off'}[BASE]; BL={'none_0':'no exo','pipe_0':'exo, motor off'}[BASE]
A,B=load(BASE),load('pipe_2'); n=min(len(A),len(B)); t=np.arange(n)/500; d=B[:n,2]-A[:n,2]; e=B[:n,48]
F=np.load('frozen/metrics_S8.npz'); pct=100*(F['2Nm_R_w_hum'].mean()/F[f'{BN}_R_w_hum'].mean()-1)
fig=plt.figure(figsize=(12.8,2.4),dpi=100); ax=fig.add_axes([0.06,0.2,0.74,0.6])
ff=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgba','-s','1280x240','-r','50','-i','-','-pix_fmt','yuv420p','-c:v','libx264',sys.argv[1]],stdin=subprocess.PIPE)
for k in range(500):
    i=min(k*10,n-1); now=t[i]; ax.cla()
    ax.plot(t[:i+1],d[:i+1],color='#08519c',lw=2,label=f'skeleton hip torque: phase control − {BL}')
    ax.plot(t[:i+1],e[:i+1],color='#1a7f37',lw=2,label='exo torque')
    ax.set_xlim(now-3,now+.05); ax.set_ylim(-4,4); ax.axhline(0,color='k',lw=.6); ax.axvline(now,color='k',lw=.8)
    ax.spines[['top','right']].set_visible(False); ax.set_xlabel('time (s)',fontsize=10); ax.set_ylabel('torque (Nm, + flexion)',fontsize=10)
    ax.legend(frameon=False,fontsize=10,loc='upper left',ncol=2)
    ax.set_title(f'Right hip: change in skeleton torque, phase control (2 Nm) vs {BL}',fontsize=12,weight='bold',loc='left')
    for txt in list(fig.texts): txt.remove()
    fig.text(0.82,0.62,f'change now\n{d[i]:+.2f} Nm',color='#08519c',fontsize=13,weight='bold',va='center')
    fig.text(0.82,0.30,f'+work per stride\n{pct:+.1f}% vs {BL}',color='#333333',fontsize=12,va='center')
    fig.canvas.draw(); ff.stdin.write(np.asarray(fig.canvas.buffer_rgba()).tobytes())
ff.stdin.close(); ff.wait(); print('diff strip done')
