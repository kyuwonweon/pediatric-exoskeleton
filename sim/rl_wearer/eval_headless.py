"""Headless eval: run the trained policy in plain MuJoCo for N steps and record a video."""
import sys
from loco_mujoco import TaskFactory
from loco_mujoco.algorithms import PPOJax
from omegaconf import OmegaConf
agent_conf, agent_state = PPOJax.load_agent(sys.argv[1])
config = agent_conf.config
OmegaConf.set_struct(config, False)
config.experiment.env_params["headless"] = True
config.experiment.env_params["goal_params"]["visualize_goal"] = False
factory = TaskFactory.get_factory_cls(config.experiment.task_factory.name)
env, traj = factory.make(**config.experiment.env_params, **config.experiment.task_factory.params)
PPOJax.play_policy_mujoco(env, agent_conf, agent_state, deterministic=True, n_steps=int(sys.argv[2]) if len(sys.argv) > 2 else 1500,
                          record=True, train_state_seed=0)
