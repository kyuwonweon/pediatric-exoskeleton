"""phase_replay.py ROLL.npz OUT.npz: re-runs the user's LegPipeline offline on the logged hip angles (50 Hz, same samples the
rollout fed it), so the phase estimate can be plotted. Deterministic: same input -> same output as during the rollout."""
import sys, numpy as np
import os; sys.path.insert(0,os.path.join(os.path.dirname(os.path.abspath(__file__)),'../../../..','kinematic_control'))
from kinematic_control.ros.phase_controller_node import LegPipeline
from kinematic_control.torque_map import TorqueMap
from kinematic_control.estimation.phase_portrait.phase_portrait import load_lookup
D=np.load(sys.argv[1])['data']; X=D[D[:,0]==D[0,0]]; tm,lk=TorqueMap.load(peak_Nm=2.0),load_lookup()
pipes=[LegPipeline('right',tm,lk),LegPipeline('left',tm,lk)]; out=[]
# rows are 500 Hz substeps, 5 per 10 ms env step; the controller was fed at every 2nd env step = every 10th row, using qpos/qvel
# after that step; the logged q is the state BEFORE each substep, so row 10k is the state the controller saw at t=k*0.02
qv=np.gradient(X[:,[17,22]],0.002,axis=0)
for k in range(0,len(X),10):
    t=k/500; r=[p.step(t,float(np.degrees(X[k,c])),float(np.degrees(qv[k,j]))) for j,(p,c) in enumerate(zip(pipes,(17,22)))]
    out.append([t,r[0][1],r[0][2],r[0][3],r[0][5],r[1][1],r[1][2],r[1][3],r[1][5]])
O=np.array(out); np.savez(sys.argv[2],rows=O,cols=np.array(['t','angR','phR','walkR','tauR','angL','phL','walkL','tauL']))
e=np.interp(O[:,0],np.arange(len(X))/500,X[:,48]); m=O[:,4]
print('replayed',len(O),'ticks; logged exo R vs replay (lag 70 ms): corr %.3f'%np.corrcoef(np.interp(O[:,0]+0.07,O[:,0],m)[50:-10],e[50:-10]+0*e[50:-10])[0,1] if np.std(m)>0 else 'no torque')
