import numpy as np, mujoco
from loco_mujoco import TaskFactory
from loco_mujoco.algorithms import PPOJax
from omegaconf import OmegaConf
c,s=PPOJax.load_agent('../../outputs/abl_A/PPOJax_saved.pkl'); k=c.config; OmegaConf.set_struct(k,False)
k.experiment.env_params['headless']=True; k.experiment.env_params['goal_params']['visualize_goal']=False
env,traj=TaskFactory.get_factory_cls(k.experiment.task_factory.name).make(**k.experiment.env_params,**k.experiment.task_factory.params)
mujoco.mj_saveModel(env._model,'model.mjb',None); np.save('traj_qpos.npy',np.array(traj.data.qpos)[:88000]); m=env._model
for g in range(m.ngeom):
    b=m.body(m.geom_bodyid[g]).name
    if b.startswith(('calcn_r','toes_r')) : print(b,m.geom(g).name,m.geom_type[g],m.geom_size[g].round(3),m.geom_pos[g].round(3),'contype',m.geom_contype[g],m.geom_conaffinity[g])
print('npair',m.npair)
for p in range(m.npair): print([m.geom(x).name for x in(m.pair_geom1[p],m.pair_geom2[p])])
