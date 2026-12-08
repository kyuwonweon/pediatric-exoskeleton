"""Places the user's exo model (exo_mujoco/exo_bench.xml: waist band, two motors, two arms with cuffs) on the skeleton, for
rendering only. Band + motors: centred between the two hip joints, band wrapped behind the pelvis (bench +x -> behind).
Arms: pivot on the motor axis (hip-joint centre, 0.15 m lateral like the bench), rotated about the lateral axis so each arm
points along its thigh (hip centre -> knee) in the sagittal plane. id1 = +y side (left), id2 = -y (right), as on the bench."""
import numpy as np, mujoco
B=mujoco.MjModel.from_xml_path(__import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)),'../../../exo_model/exo_bench.xml')); bd=mujoco.MjData(B); mujoco.mj_forward(B,bd)
O=np.array([0,0,1.0]); RZ=np.diag([-1,-1,1.0]); EXO_RGBA=np.array([0.12,0.25,0.55,1.0]); MOTOR_OUT=0.04   # one colour for band/arms/cuffs; motor axis this far outside the hip joint centre
belt=[]; arms={1:[],2:[]}
for g in range(B.ngeom):
    b=B.geom_bodyid[g]; item=(int(B.geom_type[g]),B.geom_size[g].copy(),B.geom_rgba[g].copy())
    if b==0 and B.geom_type[g]==mujoco.mjtGeom.mjGEOM_CYLINDER: continue      # motors drawn per hip below
    if b==0: belt.append((item[0],item[1],EXO_RGBA,RZ@(bd.geom_xpos[g]-O),RZ@bd.geom_xmat[g].reshape(3,3)))
    else:
        k=1 if B.body(b).name=='arm_id1' else 2; A=bd.xpos[b]
        arms[k].append((item[0],item[1],EXO_RGBA,bd.geom_xpos[g]-A,bd.geom_xmat[g].reshape(3,3)))
DIR={k:np.mean([it[3] for it in v],0) for k,v in arms.items()}   # mean arm geom position in its frame ~ along the bar
def add_exo(scn,m,d,col_scale=1.0):
    fr,fl=d.xpos[m.body('femur_r').id],d.xpos[m.body('femur_l').id]; H=(fr+fl)/2
    def put(typ,size,pos,mat,rgba):
        if scn.ngeom>=scn.maxgeom: return
        g=scn.geoms[scn.ngeom]; mujoco.mjv_initGeom(g,typ,size,pos,mat.ravel(),rgba.astype(np.float32)); scn.ngeom+=1
    for typ,size,rgba,p,R in belt: put(typ,size,H+p,R,rgba)
    cuffs={}
    for k,hip,knee in ((1,fl,d.xpos[m.body('tibia_l').id]),(2,fr,d.xpos[m.body('tibia_r').id])):
        t=knee-hip; at=np.arctan2(t[2],t[0]); dd=DIR[k]; ad=np.arctan2(dd[2],dd[0]); b=ad-at; c,s=np.cos(b),np.sin(b)
        R=np.array([[c,0,s],[0,1,0],[-s,0,c]]); side=1 if k==1 else -1
        A=hip+np.array([0,side*MOTOR_OUT,0])                      # pivot = motor axis, right at this hip joint
        put(mujoco.mjtGeom.mjGEOM_CYLINDER,np.array([0.0345,0.015,0]),A+np.array([0,side*0.015,0]),np.array([[1,0,0],[0,0,-1],[0,1,0.]]),np.array([0.08,0.08,0.08,1]))
        A=A+np.array([0,side*0.035,0])                              # arm plate sits just outside the motor face
        for typ,size,rgba,p,Rg in arms[k]: put(typ,size,A+R@p,R@Rg,rgba)
        cuffs[k]=A+R@dd
    return cuffs   # world position of each cuff (1 = left, 2 = right)
