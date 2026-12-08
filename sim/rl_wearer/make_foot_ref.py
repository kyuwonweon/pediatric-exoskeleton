"""AB01 measured per-foot force on rez_traj's phase clock -> foot_ref.npy (8000,2,3): fx/BW, fz/BW, fz*lever/BW (m, model size)."""
import numpy as np,sys; sys.path.insert(0,'.'); from rez_traj import H,loop_motion
Z=np.load(f'{H}/ab01.npz'); K=np.load(f'{H}/ik_lean0.npz'); R=np.load(f'{H}/id.npz'); A,B=int(K['A']),int(K['B']); SC=.977; BW=float(R['Mp'])*9.81
hs=K['hsR']; per=float(np.mean(np.diff(hs))); N=B-A; t=np.arange(N); pa=np.interp(t,hs,np.arange(len(hs))); w=(t>=hs[0])&(t<hs[-1])
n=8000; pn=np.arange(n)/per; out=np.zeros((n,2,3)); G=np.linspace(0,1,201)
for f,(s,off) in enumerate((('R',.953),('L',.938))):
    F=R['F'+s]; ank=.5*(Z[f'm_{s}ANK'][A:B,0]+Z[f'm_{s}ANKM'][A:B,0]); lev=SC*(Z[f'forceplates_CoP_{s}'][A:B,1]/1000+off-ank)
    q=np.stack([F[:,0],F[:,2],np.where(F[:,2]>20,F[:,2]*lev,0)],1)/BW; q[F[:,2]<=20]=0
    P=pa%1; k=np.floor(pa).astype(int); cyc=[]
    for c in range(len(hs)-1):
        i=w&(k==c); cyc.append([np.interp(G,np.r_[P[i],1],np.r_[q[i,j],q[min(hs[c+1],N-1),j]]) for j in range(3)])
    cyc=np.array(cyc); mu=cyc.mean(0); print(s,'strides',len(cyc),'peak fz %.2f, fx %.2f..%.2f, lever cm at 10/30/50%%:'%(mu[1].max(),mu[0].min(),mu[0].max()),[round(100*mu[2,int(2*p)]/max(mu[1,int(2*p)],.05),1) for p in((10,30,50) if s=='R' else(60,80,99))],'stride sd',cyc.std(0).mean(1).round(3))
    for j in range(3): out[:,f,j]=np.interp(pn%1,G,mu[j])
print('sum fz mean',out[...,1].sum(1).mean(),'sum fx mean',out[...,0].sum(1).mean(),'period',per); np.save('foot_ref.npy',out)
