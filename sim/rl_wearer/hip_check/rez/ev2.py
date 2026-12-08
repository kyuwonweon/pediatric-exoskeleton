import sys,numpy as np
Z=np.load('loopQ.npy'); per=115.375
for n in sys.argv[1:]:
    z=np.load(n); D=z['data']; Ms=float(z['mass']); print('==',n)
    for e in np.unique(D[:,0])[:6]:
        X=D[D[:,0]==e]; 
        if len(X)<2500: continue
        T=np.arange(len(X))/500; q=X[:,10:]; print(f' ep {e:.0f}: len {T[-1]:.1f}s speed 1st half {np.polyfit(T[:len(T)//2],q[:len(T)//2,0],1)[0]:.2f} 2nd half {np.polyfit(T[len(T)//2:],q[len(T)//2:,0],1)[0]:.2f}, y drift {q[-1,1]-q[0,1]:+.2f}, traj idx {X[0,1]:.0f}->{X[-1,1]:.0f}',end=' ')
        idx=X[:,1]; ref=np.stack([np.interp(idx,np.arange(len(Z)),Z[:,k]) for k in range(7,17)],1); print('joint rmse deg',np.degrees(np.sqrt(((q[:,7:17]-ref)**2).mean(0))).round(1))
