"""Fit the skeleton to AB01's markers frame by frame (one unbroken 11 s segment). Writes ik.npz."""
import numpy as np,mujoco
from scipy.signal import butter,filtfilt
m=mujoco.MjModel.from_binary_path('../abl/model.mjb'); d=mujoco.MjData(m); z=np.load('ab01.npz'); A,B=62,1153; N=B-A
lo=lambda x,fc=12:filtfilt(*butter(2,fc/50),x,axis=0); M={k[2:]:lo(z[k][A:B]) for k in z.files if k.startswith('m_')}
BELT=1.283; t=np.arange(N)*.01
SC=.846/.866
for k in M: M[k]=SC*(M[k]+np.c_[BELT*t,0*t,0*t])
print('size scale %.3f -> speed %.3f'%(SC,SC*BELT))
unit=lambda x:x/np.linalg.norm(x,axis=-1,keepdims=True); hs=[h-A for h in z['hsR'].astype(int) if A<=h<B]; hl=[h-A for h in z['hsL'].astype(int) if A<=h<B]
# pelvis: mean ASIS/PSIS frame. hip centres by Harrington 2007 regression (ASIS frame)
asi=.5*(M['LASI']+M['RASI']); psi=.5*(M['LPSI']+M['RPSI']); y=unit(M['LASI']-M['RASI']); x=asi-psi; x=unit(x-(x*y).sum(1)[:,None]*y); zz=np.cross(x,y); Rp=np.stack([x,y,zz],-1)
PD=np.linalg.norm(asi-psi,axis=1).mean(); PW=np.linalg.norm(M['LASI']-M['RASI'],axis=1).mean()
hip={s:asi+np.einsum('nij,j->ni',Rp,np.array([-.24*PD-.0099,sg*(.33*PW+.0073),-.30*PW-.0109])) for s,sg in(('L',1),('R',-1))}
J=lambda s,a,b:.5*(M[s+a]+M[s+b]); kne={s:J(s,'KNE','KNEM') for s in'LR'}; ank={s:J(s,'ANK','ANKM') for s in'LR'}; ball={s:J(s,'1M','5M') for s in'LR'}
thigh=np.mean([np.linalg.norm(hip[s]-kne[s],axis=1).mean() for s in'LR']); shank=np.mean([np.linalg.norm(kne[s]-ank[s],axis=1).mean() for s in'LR']); print('AB01 thigh %.3f shank %.3f sum %.3f hip width %.3f | model .366 .480 .846 .171'%(thigh,shank,thigh+shank,np.linalg.norm(hip['L']-hip['R'],axis=1).mean()))
# phase
ph=np.full(N,np.nan)
for a,b in zip(hs[:-1],hs[1:]): ph[a:b+1]=np.linspace(0,1,b-a+1)%1
per=np.mean(np.diff(hs)); i0,i1=hs[0],hs[-1]; ph[:i0]=((np.arange(i0)-i0)/per)%1; ph[i1:]=((np.arange(N-i1))/per)%1
# neutral foot: midstance 15-30% (heel->ball direction), separately per foot
fwd={}; flat={}
for s,h in(('R',hs),('L',hl)):
    v=unit(ball[s]-M[s+'HEE']); w=np.concatenate([np.arange(a+17,a+33) for a in h if a+33<N]); flat[s]=np.arcsin(v[w,2].mean()); pitch=np.arcsin(v[:,2])-flat[s]; yaw=np.arctan2(v[:,1],v[:,0]); fwd[s]=(pitch,yaw)
    print(s,'ankle height flat %.3f (model .062), yaw mean %.1f deg'%(ank[s][w,2].mean(),np.degrees(yaw[w].mean())))
az=np.mean([ank[s][np.concatenate([np.arange(a+17,a+33) for a in h if a+33<N]),2].mean() for s,h in(('R',hs),('L',hl))])
# recording's mean torso and arm pattern by stride phase
QT=np.load('../abl/traj_qpos.npy')[2000:8000]; dd=mujoco.MjData(m); rel=[];TR=[]
for q in QT: dd.qpos[:]=q; mujoco.mj_kinematics(m,dd); rel.append(dd.body('calcn_r').xpos[0]-q[0]); R0=dd.body('torso').xmat.reshape(3,3); TR.append(R0.copy())
rel=np.array(rel); TR=np.array(TR); pk=[i for i in range(40,len(QT)-40) if rel[i]==rel[i-40:i+41].max()]; pr=np.full(len(QT),np.nan)
for a,b in zip(pk[:-1],pk[1:]):
    if b-a<160: pr[a:b]=np.linspace(0,1,b-a,endpoint=False)
def pmean(Y):
    ok=np.isfinite(pr); c=[np.ones(ok.sum())]; e=[np.ones(N)]
    for k in(1,2,3): c+=[np.cos(2*np.pi*k*pr[ok]),np.sin(2*np.pi*k*pr[ok])]; e+=[np.cos(2*np.pi*k*ph),np.sin(2*np.pi*k*ph)]
    return np.stack(e,1)@np.linalg.lstsq(np.stack(c,1),Y[ok],rcond=None)[0]
arm=[j for j in range(m.njnt) if any(x in m.joint(j).name for x in('arm','elbow','pro_sup','wrist'))]; aq=[m.jnt_qposadr[j] for j in arm]; armref=pmean(QT[:,aq])
tr=pmean(TR.reshape(len(TR),9)).reshape(N,3,3); U,_,V=np.linalg.svd(tr); Tref=U@V; LEAN=float(__import__('sys').argv[2]) if len(__import__('sys').argv)>2 else 0.; up_=Tref[:,:,1].mean(0); print('trunk lean forward (deg, mean): %.1f, plus %.0f'%(np.degrees(np.arctan2(up_[0],up_[2])),LEAN)); _c,_s=np.cos(np.radians(LEAN)),np.sin(np.radians(LEAN)); Tref=np.array([[_c,0,_s],[0,1,0],[-_s,0,_c]])@Tref
# model neutral
d.qpos[:]=m.qpos0; mujoco.mj_forward(m,d); Cn=d.body('calcn_r').xmat.reshape(3,3).copy(); Pn=d.body('pelvis').xmat.reshape(3,3).copy()
Ry=lambda a:np.array([[np.cos(a),0,np.sin(a)],[0,1,0],[-np.sin(a),0,np.cos(a)]]); Rz=lambda a:np.array([[np.cos(a),-np.sin(a),0],[np.sin(a),np.cos(a),0],[0,0,1]])
tilt=np.arctan2(x[:,2],np.hypot(x[:,0],x[:,1])).mean(); 
rec_tilt=np.mean([np.arctan2((TRR:=0),1)])
wt=lambda f,key:f
FT={}
for s,h,sg in(('R',hs,1),('L',hl,-1)):
    xx=unit(ball[s]-M[s+'HEE']); yy=sg*(M[s+'1M']-M[s+'5M']); yy=unit(yy-(yy*xx).sum(1)[:,None]*xx); Rf=np.stack([xx,yy,np.cross(xx,yy)],-1)
    w=np.concatenate([np.arange(a+17,a+33) for a in h if a+33<N]); Bm=sum(Rf[i].T@Rz(fwd[s][1][i])@Cn for i in w); U_,_,V_=np.linalg.svd(Bm); FT[s]=Rf@(U_@V_)
jid={k:m.joint(k).id for k in[m.joint(j).name for j in range(m.njnt)]}; free=[j for j in range(m.nv) if j not in[m.jnt_dofadr[a] for a in arm]]
PT=float(__import__('sys').argv[1]) if len(__import__('sys').argv)>1 else 0.0    # extra anterior pelvis tilt of the model vs (marker tilt - mean), deg
VK={s:z[f'jointAngles_KneeAngles_{s}'][A:B,0] for s in'LR'}; VA={s:z[f'jointAngles_AnkleAngles_{s}'][A:B,0]-3 for s in'LR'}
Q=np.zeros((N,m.nq)); q=m.qpos0.copy(); q[:3]=.5*(hip['L'][0]+hip['R'][0])+[.0722,0,.0675]; q[2]=.96
def rotvec(R):
    u=np.zeros(3); qq=np.zeros(4); mujoco.mju_mat2Quat(qq,R.ravel().copy()); mujoco.mju_quat2Vel(u,qq,1.0); return u
E=np.zeros((N,10)); jp=np.zeros((3,m.nv)); jr=np.zeros((3,m.nv)); mid=.5*(hip['L']+hip['R']); yaw0=0
for i in range(N):
    q[aq]=armref[i]; Rpel=Rp[i]@Ry(np.radians(0)) ; Rpel=Rpel@Ry(tilt+np.radians(PT))@Pn        # remove mean marker tilt, add chosen offset
    # work in root quaternion frame
    for it in range(40 if i==0 else 25):
        d.qpos[:]=q; mujoco.mj_kinematics(m,d); mujoco.mj_comPos(m,d); r=[];Jm=[]
        def pos(p,body,target,w):
            mujoco.mj_jac(m,d,jp,None,np.array(p),body); r.append(w*(target-p)); Jm.append(np.reshape(w,(-1,1))*jp.copy())
        def ori(body,Rt,w):
            mujoco.mj_jacBody(m,d,None,jr,body); w=np.asarray(w)*np.ones(3); R0=d.xmat[body].reshape(3,3); r.append(w*rotvec(Rt@R0.T)); Jm.append(w[:,None]*jr.copy())
        for s,c in(('R','r'),('L','l')):
            tg=ank[s][i]+[0,0,d0] if (d0:=.0617906-az) is not None else 0
            pos(d.xanchor[jid['ankle_angle_'+c]],m.body('calcn_'+c).id,tg,30.)
            ht=hip[s][i]+[0,0,d0]; pos(d.xanchor[jid['hip_flexion_'+c]],m.body('pelvis').id,ht,np.array([20.,6.,12.]) )
            pos(d.xanchor[jid['knee_angle_'+c]],m.body('tibia_'+c).id,hip[s][i]+(kne[s][i]-hip[s][i])*.366/thigh+[0,0,d0],np.array([2.,2.,0.]))
            p_,yw=fwd[s][0][i],fwd[s][1][i]; ori(m.body('calcn_'+c).id,FT[s][i],1.)
        for c,s in(('r','R'),('l','L')):                # weak pull to the Vicon angles (avoids the straight-knee singularity)
            for nm,a,w in(('knee_angle',-max(np.radians(VK[s][i]),.03),.8),('ankle_angle',np.radians(VA[s][i]),.3)):
                j=jid[f'{nm}_{c}']; row=np.zeros((1,m.nv)); row[0,m.jnt_dofadr[j]]=w; r.append([w*(a-q[m.jnt_qposadr[j]])]); Jm.append(row)
        ori(m.body('pelvis').id,Rpel,3.); ori(m.body('torso').id,Tref[i],2.)
        r_=np.concatenate(r); J_=np.vstack(Jm)[:,free]; dq=np.zeros(m.nv); dq[free]=np.linalg.solve(J_.T@J_+3e-2*np.eye(len(free)),J_.T@r_); mujoco.mj_integratePos(m,q,dq,1.)
        for j in range(1,m.njnt): k=m.jnt_qposadr[j]; q[k]=np.clip(q[k],*((-.6,.6) if 'ankle' in m.joint(j).name else (-1.4,-.0) if 'knee' in m.joint(j).name and False else m.jnt_range[j]))
    d.qpos[:]=q; mujoco.mj_kinematics(m,d); Q[i]=q
    E[i]=[*(1000*np.linalg.norm(d.xanchor[jid['ankle_angle_'+c]]-(ank[s][i]+[0,0,d0])) for s,c in(('R','r'),('L','l'))),*(1000*np.linalg.norm(d.xanchor[jid['hip_flexion_'+c]]-(hip[s][i]+[0,0,d0])) for s,c in(('R','r'),('L','l'))),*(1000*np.linalg.norm(d.xanchor[jid['knee_angle_'+c]]-(kne[s][i]+[0,0,d0])) for s,c in(('R','r'),('L','l'))),0,0,0,0]
print('IK error mm (mean/max): ankle R %.0f/%.0f L %.0f/%.0f, hip R %.0f/%.0f L %.0f/%.0f, knee (different segment split) R %.0f L %.0f'%(E[:,0].mean(),E[:,0].max(),E[:,1].mean(),E[:,1].max(),E[:,2].mean(),E[:,2].max(),E[:,3].mean(),E[:,3].max(),E[:,4].mean(),E[:,5].mean()))
HA=lambda k:z['jointAngles_'+k][A:B,0]
for nm,k in(('hip_flexion','HipAngles'),('knee_angle','KneeAngles'),('ankle_angle','AnkleAngles')):
    for c,s in(('r','R'),('l','L')):
        a=np.degrees(Q[:,m.jnt_qposadr[jid[f'{nm}_{c}']]])*(-1 if nm=='knee_angle' else 1); b=HA(f'{k}_{s}'); print(f'  {nm}_{c}: fit range {a.min():.0f}..{a.max():.0f}, vicon {b.min():.0f}..{b.max():.0f}, corr {np.corrcoef(a,b)[0,1]:.3f}, offset {np.mean(a-b):+.1f}')
lim=[(m.joint(j).name,round(float(100*np.mean((Q[:,m.jnt_qposadr[j]]<m.jnt_range[j,0]-.01)|(Q[:,m.jnt_qposadr[j]]>m.jnt_range[j,1]+.01))))) for j in range(1,m.njnt)]; print('outside joint range %:',[x for x in lim if x[1]>0])
np.savez(f'ik_lean{LEAN:g}.npz',Q=Q,hsR=hs,hsL=hl,ph=ph,A=A,B=B,d0=d0,ankL=ank['L'],ankR=ank['R'])
