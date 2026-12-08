"""render_exo.py PKL ROLL.npz OUT.mp4 T0 SECS LABEL: replays logged qpos (plain MuJoCo, no physics) with a side camera
following the pelvis; each thigh gets an arrow whose length/colour shows the exo torque (green = flexion, orange = extension).
50 fps, 640x480. Run from hip_check/rez's parent with the locomujoco venv."""
import sys, subprocess, numpy as np, mujoco
sys.path.insert(0,'../..'); sys.path.insert(0,'../rez')
from loco_mujoco.algorithms import PPOJax
from omegaconf import OmegaConf
import rez_traj
from exo_geoms import add_exo
c,_=PPOJax.load_agent(sys.argv[1]); k=c.config; OmegaConf.set_struct(k,False); k.experiment.env_params['headless']=True; k.experiment.env_params['goal_params']['visualize_goal']=False
env,_=rez_traj.make(k); m=env._model; d=mujoco.MjData(m)
D=np.load(sys.argv[2])['data']; t0,secs=float(sys.argv[4]),float(sys.argv[5]); label=sys.argv[6]; WORN=len(sys.argv)<8 or sys.argv[7]!='noexo'
ep=D[:,0]; e0=ep[0]; X=D[ep==e0]; X=X[int(t0*500):int((t0+secs)*500):10]
import os; W,H=int(os.environ.get('W',640)),int(os.environ.get('H',480)); m.vis.global_.offwidth=max(W,m.vis.global_.offwidth); m.vis.global_.offheight=max(H,m.vis.global_.offheight); r=mujoco.Renderer(m,H,W); cam=mujoco.MjvCamera(); cam.type=mujoco.mjtCamera.mjCAMERA_FREE; cam.distance=float(os.environ.get('CAMD',3.2)); cam.elevation=-5; cam.azimuth=90
th=[m.body(n).id for n in('femur_r','femur_l')]
ff=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r','50','-i','-','-pix_fmt','yuv420p','-c:v','libx264',sys.argv[3]],stdin=subprocess.PIPE)
for row in X:
    d.qpos[:]=row[10:10+m.nq]; mujoco.mj_forward(m,d)
    cam.lookat[:]=[d.qpos[0],d.qpos[1],0.9]; r.update_scene(d,cam)
    def add(typ,size,pos,mat,col):
        if r.scene.ngeom>=r.scene.maxgeom: return None
        g=r.scene.geoms[r.scene.ngeom]; mujoco.mjv_initGeom(g,typ,np.array(size,float),np.array(pos,float),np.array(mat,float).ravel(),np.array(col,dtype=np.float32)); r.scene.ngeom+=1; return g
    cuffs=add_exo(r.scene,m,d) if WORN else None
    for i,tau in enumerate(row[48:50]):
        if not WORN or abs(tau)<0.02: continue
        p=cuffs[2 if i==0 else 1]+np.array([0,(-0.06 if i==0 else 0.06),0])
        col=[0.1,0.85,0.2,1]; g=add(mujoco.mjtGeom.mjGEOM_ARROW,[0,0,0],[0,0,0],np.eye(3),col)
        if g is not None: mujoco.mjv_connector(g,mujoco.mjtGeom.mjGEOM_ARROW,0.03,p,p+np.array([np.sign(tau),0,0])*0.22*abs(tau))
    ff.stdin.write(r.render().tobytes())
ff.stdin.close(); ff.wait(); print('wrote',sys.argv[3],len(X),'frames')
