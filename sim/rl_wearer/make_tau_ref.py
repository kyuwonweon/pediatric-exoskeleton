"""AB01 measured sagittal hip moment (Nm/kg, flexion +) on rez_traj's phase clock -> tau_ref.npy (8000,2) R,L"""
import numpy as np,sys; sys.path.insert(0,'.'); from rez_traj import H
Z=np.load(f'{H}/ab01.npz'); K=np.load(f'{H}/ik_lean0.npz'); A,B=int(K['A']),int(K['B']); hs=K['hsR']; per=float(np.mean(np.diff(hs))); N=B-A; t=np.arange(N); pa=np.interp(t,hs,np.arange(len(hs))); n=8000; G=np.linspace(0,1,201); out=np.zeros((n,2))
for f,s in enumerate('RL'):
    h=Z[f'jointMoments_HipMoment_{s}'][A:B,0]; cyc=[]
    for c in range(len(hs)-1):
        i=(t>=hs[c])&(t<=hs[c+1]); cyc.append(np.interp(G,pa[i]-c,h[i]))
    cyc=np.array(cyc); mu=cyc.mean(0); print(s,'strides',len(cyc),'sd %.3f'%cyc.std(0).mean(),'max %.2f min %.2f'%(mu.max(),mu.min()),'wrap gap %.3f'%abs(mu[0]-mu[-1])); out[:,f]=np.interp((np.arange(n)/per)%1,G,mu)
np.save('tau_ref.npy',out)
