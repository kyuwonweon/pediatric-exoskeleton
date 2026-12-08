"""Exo hip torque (Nm, + = flexion) on rez_traj's phase clock -> exo_ref.npy (8000,2) R,L, at peak 1 Nm (scale later).
Uses the user's real TorqueMap (kinematic_control, models/torque_model.json), stride 1.25 m, level, no lead: the
'perfect phase' version of the controller (phase from the reference clock). R heel strike = sample 0, L offset 0.487
stride (AB01). Run with the virtual-bench Python environment."""
import sys,numpy as np
import os; sys.path.insert(0,os.path.join(os.path.dirname(os.path.abspath(__file__)),'../..','kinematic_control'))
from kinematic_control.torque_map import TorqueMap
tm=TorqueMap.load(peak_Nm=1.0); per=115.375; n=8000; G=np.linspace(0,1,401)
prof=np.array([tm.command(p,0.0,1.25,0.0) for p in G[:-1]]); prof=np.r_[prof,prof[0]]
ph=np.arange(n)/per; out=np.stack([np.interp(ph%1,G,prof),np.interp((ph-0.487)%1,G,prof)],1)
print('profile at peak 1: max %.3f at %.0f%%, min %.3f at %.0f%%'%(prof.max(),100*G[prof.argmax()],prof.min(),100*G[prof.argmin()]))
np.save('exo_ref.npy',out.astype(np.float32))
