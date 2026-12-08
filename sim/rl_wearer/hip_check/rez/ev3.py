"""ev3.py NPZ...: UNREWARDED knee/ankle sagittal moments (net = actuator+passive+limit, Nm/kg) vs AB01 measured, per stride
(heel strike = own-foot vertical force crossing 5% BW, same as ev.py). Sign: the model's dof sign is flipped where needed so that
it matches AB01's Vicon convention; the flip is fixed here once (from the rez_FK/FT baseline, see SIGN) and never refit per run."""
import sys,numpy as np
Z=np.load('ab01.npz'); G=np.arange(101)
SIGN={'Knee':float(sys.argv[1]),'Ankle':float(sys.argv[2])}
REF={}
for j in('Knee','Ankle'):
    for s in'RL':
        m=Z[f'jointMoments_{j}Moment_{s}'][:,0]/1000. if np.nanmax(np.abs(Z[f'jointMoments_{j}Moment_{s}'][:,0]))>50 else Z[f'jointMoments_{j}Moment_{s}'][:,0]
        hs=Z['hs'+s].astype(int); X=[m[a:a+116] for a in hs if a+116<len(m) and not np.isnan(m[a:a+116]).any()]
        REF[j,s]=np.mean([np.interp(G,np.linspace(0,100,116),x) for x in X],0)
for n in sys.argv[3:]:
    z=np.load(n); D=z['data']; Ms=float(z['mass']); BW=Ms*9.81; print('==',n)
    for f,s in enumerate('RL'):
        A={'Knee':[],'Ankle':[]}
        for e in np.unique(D[:,0]):
            X=D[D[:,0]==e]; g=X[:,4+3*f+2]; hs=np.flatnonzero((g[1:]>.05*BW)&(g[:-1]<=.05*BW))+1; hs=[i for i in hs if i>500 and g[max(0,i-50):i].max()<.05*BW]
            for a,b in zip(hs[:-1],hs[1:]):
                if 400<b-a<800:
                    x=np.linspace(0,100,b-a)
                    for j,c in(('Knee',-4+f),('Ankle',-2+f)): A[j].append(SIGN[j]*np.interp(G,x,X[a:b,c])/Ms)
        for j in A:
            mu=np.mean(A[j],0); r=REF[j,s]
            print(f' {s} {j:5s} n={len(A[j])} corr {np.corrcoef(mu,r)[0,1]:+.2f} rmse {np.sqrt(((mu-r)**2).mean()):.2f} | peak sim {mu.max():+.2f} ref {r.max():+.2f}, min sim {mu.min():+.2f} ref {r.min():+.2f}')
