import sys,numpy as np
Z=np.load('ab01.npz'); per=115.375; G=np.arange(101)
M={}
for s in'RL':
    hm=Z[f'jointMoments_HipMoment_{s}'][:,0]; hs=Z['hs'+s].astype(int); X=[hm[a:a+116] for a in hs if a+116<len(hm) and not np.isnan(hm[a:a+116]).any()]; M[s]=np.mean([np.interp(G,np.linspace(0,100,116),x) for x in X],0)
fzm={s:-Z[f'forceplates_Force_{s}'][:,2]/87/9.81 for s in'RL'}
print('AB01: R/L flex peak %.2f/%.2f ext %.2f/%.2f'%(M['R'].max(),M['L'].max(),M['R'].min(),M['L'].min()))
for n in sys.argv[1:]:
    z=np.load(n); D=z['data']; Ms=float(z['mass']); BW=Ms*9.81; print('==',n,'rows',len(D),'episodes',len(np.unique(D[:,0])),'speed',np.round(np.mean([(X[-1,10]-X[0,10])/(len(X)/500) for X in(D[D[:,0]==e] for e in np.unique(D[:,0])) if len(X)>500]),3))
    for f,s in enumerate('RL'):
        A=[];F=[]
        for e in np.unique(D[:,0]):
            X=D[D[:,0]==e]; g=X[:,4+3*f+2]; hs=np.flatnonzero((g[1:]>.05*BW)&(g[:-1]<=.05*BW))+1; hs=[i for i in hs if i>500 and g[max(0,i-50):i].max()<.05*BW]
            for a,b in zip(hs[:-1],hs[1:]):
                if 400<b-a<800: x=np.linspace(0,100,b-a); A.append(np.interp(G,x,X[a:b,2+f])/Ms); F.append(np.interp(G,x,g[a:b])/BW)
        A=np.array(A); F=np.array(F); mu=A.mean(0)
        if not len(A): print(s,'no strides'); continue
        print(f' {s} n={len(A)} |',' '.join(f'{p}%:{mu[p]:+.2f}({M[s][p]:+.2f})' for p in(5,10,20,30,36,41,45,50,55,60)),f'| flex peak {np.median(A[:,30:65].max(1)):.2f} ({M[s][30:65].max():.2f}) at {A[:,30:65].mean(0).argmax()+30}% ext {np.median(A[:,:20].min(1)):.2f} ({M[s][:20].min():.2f}) | corr {np.corrcoef(mu,M[s])[0,1]:.2f} rmse {np.sqrt(((mu-M[s])**2).mean()):.2f} | GRF peak {np.median(F.max(1)):.2f}, 0-5% {np.median(F[:,:6].max(1)):.2f} BW')
