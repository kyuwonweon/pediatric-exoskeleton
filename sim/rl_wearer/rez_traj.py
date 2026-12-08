"""Reznick AB01 looping walk as a LocoMuJoCo trajectory. make(config) -> env, traj with that motion instead of the default recording."""
import numpy as np, mujoco, os
from loco_mujoco import TaskFactory
H=os.path.join(os.path.dirname(os.path.abspath(__file__)),'hip_check/rez')
def loop_motion(n=8000,K=12,zoff=0.003,ik='ik_lean0.npz',m=None):
    z=np.load(f'{H}/{ik}'); Q=z['Q'].copy(); ph=z['ph']; hs=z['hsR']; per=float(np.mean(np.diff(hs))); N=len(Q); t=np.arange(N)
    # absolute phase: linear between heel strikes, so stride-time variation is removed
    pa=np.interp(t,hs,np.arange(len(hs))); a=t<hs[0]; pa[a]=(t[a]-hs[0])/per; a=t>hs[-1]; pa[a]=len(hs)-1+(t[a]-hs[-1])/per
    for i in range(1,N):
        if Q[i,3:7]@Q[i-1,3:7]<0: Q[i,3:7]*=-1
    vx,x0=np.polyfit(pa,Q[:,0],1); vy,y0=np.polyfit(pa,Q[:,1],1); Y=Q.copy(); Y[:,0]-=vx*pa+x0; Y[:,1]-=vy*pa+y0
    B=lambda p:np.stack([np.ones_like(p)]+[f(2*np.pi*k*p) for k in range(1,K+1) for f in(np.cos,np.sin)],1)
    C=np.linalg.lstsq(B(pa),Y,rcond=None)[0]; res=np.sqrt(((Y-B(pa)@C)**2).mean(0)); pn=np.arange(n)/per; O=B(pn)@C; O[:,0]+=vx*pn; O[:,3:7]/=np.linalg.norm(O[:,3:7],axis=1,keepdims=True); O[:,2]+=zoff; O[:,3:7]*=-np.sign(O[0,3])   # same sign convention as the original recording (w<0): the policy reads the raw numbers
    return O,per,vx*100/per,res
def make_data(m,Q,freq,old):
    n=len(Q); V=np.zeros((n,m.nv)); dt=1/freq
    for i in range(n): a,b=max(i-1,0),min(i+1,n-1); mujoco.mj_differentiatePos(m,V[i],(b-a)*dt,Q[a],Q[b])
    return fill(m,Q,V,old)
def fill(m,Q,V,old):
    d=mujoco.MjData(m); R={k:[] for k in('xpos','xquat','cvel','subtree_com','site_xpos','site_xmat')}
    for q,v in zip(Q,V):
        d.qpos[:]=q; d.qvel[:]=v; mujoco.mj_fwdPosition(m,d); mujoco.mj_fwdVelocity(m,d)
        for k in R: R[k].append(getattr(d,k).copy())
    import jax.numpy as jnp
    up={'qpos':Q,'qvel':V,**{k:np.array(x) for k,x in R.items()}}; new={}
    for k,x in up.items():
        o=getattr(old,k)
        if o.size: new[k]=jnp.asarray(x.reshape((len(Q),)+o.shape[1:]),dtype=o.dtype)
    new['split_points']=jnp.asarray([0,len(Q)],dtype=old.split_points.dtype); return old.replace(**new)
def make(config,**kw):
    f=TaskFactory.get_factory_cls(config.experiment.task_factory.name); env,traj=f.make(**config.experiment.env_params,**config.experiment.task_factory.params)
    Q,per,v,res=loop_motion(**kw); traj2=traj.replace(data=make_data(env._model,Q,traj.info.frequency,traj.data)); traj2=env.process_trajectory(traj2); return env,traj2
