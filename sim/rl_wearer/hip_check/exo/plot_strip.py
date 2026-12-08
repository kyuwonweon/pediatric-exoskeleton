"""plot_strip.py OUT.mp4: 1280x240, 50 fps, 10 s strip: last 3 s of estimated gait phase (top) and exo torque (bottom), both legs."""
import sys,subprocess,numpy as np,matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
P=np.load('media/phase_S8_2Nm.npz')['rows']; D=np.load('frozen/S8_pipe_2.npz')['data']; X=D[D[:,0]==D[0,0]]; t=np.arange(len(X))/500
fig,ax=plt.subplots(1,2,figsize=(12.8,2.4),dpi=100); fig.subplots_adjust(left=.06,right=.99,bottom=.2,top=.86,wspace=.18)
ff=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgba','-s','1280x240','-r','50','-i','-','-pix_fmt','yuv420p','-c:v','libx264',sys.argv[1]],stdin=subprocess.PIPE)
cols={'R':'#08519c','L':'#e6550d'}
for k in range(500):
    now=k*0.02; [a.cla() for a in ax]
    m=P[:,0]<=now
    for s,c in (('R',1),('L',5)):
        ph=P[m,c+1].copy(); ph[P[m,c+2]<.5]=np.nan; ax[0].plot(P[m,0],ph,color=cols[s],lw=2,label='right' if s=='R' else 'left')
        mm=t<=now; ax[1].plot(t[mm],X[mm,48 if s=='R' else 49],color=cols[s],lw=2)
    for a in ax: a.set_xlim(now-3,now+.05); a.axvline(now,color='k',lw=.8); a.spines[['top','right']].set_visible(False); a.set_xlabel('time (s)',fontsize=10)
    ax[0].set_ylim(-.05,1.05); ax[0].set_title('estimated gait phase',fontsize=12); ax[1].set_ylim(-1.2,1.6); ax[1].axhline(0,color='k',lw=.5); ax[1].set_title('exo torque (Nm, + flexion)',fontsize=12)
    ax[0].legend(frameon=False,fontsize=10,loc='upper left',ncol=2)
    fig.canvas.draw(); ff.stdin.write(np.asarray(fig.canvas.buffer_rgba()).tobytes())
ff.stdin.close(); ff.wait(); print('strip done')
