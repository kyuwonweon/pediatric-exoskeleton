"""Reznick AB01, 1.2 m/s level: paste time-stamped strides back into a continuous 100 Hz recording.
Output frame: x forward, y left, z up (model frame), belt speed NOT added yet. Units m, N, deg, Nm/kg."""
import h5py,numpy as np
import os; f=h5py.File(os.environ.get('REZNICK_MAT',os.path.join(os.path.dirname(os.path.abspath(__file__)),'../../../../data/reznick/Normalized.mat')),'r'); t=f['Normalized/AB01/Walk/s1x2/i0']
d=t['events/StrideDetails'][()]; leg=d[3].astype(int); out={}
for L,n in((1,'L'),(2,'R')):
    s,e=d[0][leg==L],d[1][leg==L]; gap=np.flatnonzero(s[1:]!=e[:-1]); print(n,'strides',len(s),'frames',s[0],e[-1],'gaps after stride',gap,[(int(e[g]),int(s[g+1])) for g in gap])
def paste(a,mask):
    s,e=d[0][mask],d[1][mask]; T=np.arange(d[0].min(),d[1].max()+1); Y=np.full((len(T),a.shape[1]),np.nan)
    for k in range(len(s)):
        i=(T>=s[k])&(T<=e[k]); x=np.linspace(s[k],e[k],150)
        for c in range(a.shape[1]): Y[i,c]=np.interp(T[i],x,a[k,c])
    return Y
for k in t['markers']:
    L=1 if k[0]=='L' else 2; Y=paste(t['markers/'+k][()][:,:4],leg==L); vis=Y[:,3]; P=np.c_[Y[:,1],-Y[:,0],Y[:,2]]; P[vis<.999]=np.nan; out['m_'+k]=P; print(k,'visible %.1f%%'%(100*np.nanmean(vis>=.999)),end='; ')
print()
for g,ks in(('jointAngles',None),('jointMoments',None),('forceplates',None)):
    for k in t[g]:
        for L,n in((1,'L'),(2,'R')): out[f'{g}_{k}_{n}']=paste(t[f'{g}/{k}'][()][leg==L],leg==L)
out['hsL'],out['hsR']=d[0][leg==1]-d[0].min(),d[0][leg==2]-d[0].min(); np.savez('ab01.npz',**out)
