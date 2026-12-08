"""judge.py NPZ: scores a rollout against the pre-set limits in rezS2_limits.txt (same maths as ev.py/ev2.py/ev3.py)."""
import sys,numpy as np
Z=np.load('ab01.npz'); Q=np.load('loopQ.npy'); G=np.arange(101)
def ref(key,s):
    m=Z[key][:,0]; hs=Z['hs'+s].astype(int); X=[m[a:a+116] for a in hs if a+116<len(m) and not np.isnan(m[a:a+116]).any()]
    return np.mean([np.interp(G,np.linspace(0,100,116),x) for x in X],0)
z=np.load(sys.argv[1]); D=z['data']; Ms=float(z['mass']); BW=Ms*9.81; S={'Knee':-1,'Ankle':1}
out={}; eps=[D[D[:,0]==e] for e in np.unique(D[:,0])]
out['speed']=np.mean([(X[-1,10]-X[0,10])/(len(X)/500) for X in eps if len(X)>500])
jr=[]
for X in eps:
    if len(X)<2500: continue
    q=X[:,10:44]; r=np.stack([np.interp(X[:,1],np.arange(len(Q)),Q[:,k]) for k in range(7,17)],1); jr.append(np.degrees(np.sqrt(((q[:,7:17]-r)**2).mean(0))))
jr=np.array(jr); out['joint_worst']=jr.max(); names=['hfR','haR','hrR','kR','aR','hfL','haL','hrL','kL','aL']
for f,s in enumerate('RL'):
    H=[];K=[];A=[];F=[]
    for X in eps:
        g=X[:,4+3*f+2]; hs=np.flatnonzero((g[1:]>.05*BW)&(g[:-1]<=.05*BW))+1; hs=[i for i in hs if i>500 and g[max(0,i-50):i].max()<.05*BW]
        for a,b in zip(hs[:-1],hs[1:]):
            if 400<b-a<800:
                x=np.linspace(0,100,b-a); H.append(np.interp(G,x,X[a:b,2+f])/Ms); F.append(np.interp(G,x,g[a:b])/BW)
                if X.shape[1]>=48: K.append(-np.interp(G,x,X[a:b,44+f])/Ms); A.append(np.interp(G,x,X[a:b,46+f])/Ms)
    rm=lambda L,k:np.sqrt(((np.mean(L,0)-ref(k,s))**2).mean())
    out['hip_'+s]=rm(H,f'jointMoments_HipMoment_{s}'); out['heel_'+s]=np.median(np.array(F)[:,:6].max(1))
    out['knee_'+s]=rm(K,f'jointMoments_KneeMoment_{s}'); out['ankle_'+s]=rm(A,f'jointMoments_AnkleMoment_{s}')
    out['flex41_'+s]=np.mean(H,0)[41]
L={'speed':(1.20,1.30),'joint_worst':(0,3.5),'heel_R':(0,.90),'heel_L':(0,.90),'hip_R':(0,.1999),'hip_L':(0,.1999),'knee_R':(0,.26),'knee_L':(0,.26),'ankle_R':(0,.32),'ankle_L':(0,.24)}
fails=[k for k,(lo,hi) in L.items() if not lo<=out[k]<=hi]
print('JUDGE',' '.join(f'{k}={v:.3f}' for k,v in out.items()),'| worst joint',names[int(jr.max(0).argmax())])
print('JUDGE',len(L)-len(fails),'/',len(L),'pass; FAIL:',fails if fails else 'none')
