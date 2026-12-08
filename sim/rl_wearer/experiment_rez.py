"""Fine-tune from a saved policy in chunks, saving after every chunk; resumes by itself if rerun.
Overrides: +init_pkl=PATH [+traj_z_offset=0.015] ; chunk size +chunk=10e6."""
import os, sys, json, traceback, hydra, jax, numpy as np
from dataclasses import fields
from hydra.core.hydra_config import HydraConfig
from omegaconf import DictConfig, open_dict
from loco_mujoco import TaskFactory
from loco_mujoco.algorithms import PPOJax

@hydra.main(version_base=None, config_path="./", config_name="conf_skel_v2")
def main(config: DictConfig):
    out_dir = HydraConfig.get().runtime.output_dir; prog = os.path.join(out_dir, "progress.json")
    total = int(float(config.experiment.total_timesteps)); chunk = int(float(config.get("chunk", 10e6))); z = float(config.get("traj_z_offset", 0.0))
    init = config.init_pkl
    done = json.load(open(prog))["chunks"] if os.path.exists(prog) else 0
    if done: init = os.path.join(out_dir, "PPOJax_saved.pkl")
    with open_dict(config): config.experiment.total_timesteps = chunk
    assert jax.devices()[0].platform == "gpu" or os.environ.get("ALLOW_CPU"), "no GPU"
    import rez_traj; env, traj = rez_traj.make(config)
    if z:
        shift = lambda t: t.replace(data=t.data.replace(qpos=t.data.qpos.at[..., 2].add(z) if hasattr(t.data.qpos, "at") else _np_shift(t.data.qpos, z)))
        traj = shift(traj) if traj is not None else None
        env._traj = shift(env._traj)
    exo = float(config.get("exo_peak", 0.0))
    if exo:
        import exo_patch; exo_patch.apply(env, exo); print("EXO on, peak setting", exo, "Nm", flush=True)
    conf = PPOJax.init_agent_conf(env, config)
    _, state = PPOJax.load_agent(init)
    n = total // chunk
    train = jax.jit(PPOJax.build_train_fn(env, conf, mh=None))
    for i in range(done, n):
        out = train(jax.random.fold_in(jax.random.PRNGKey(int(config.get("seed", 1))), i), state, traj)
        state = out["agent_state"]; PPOJax.save_agent(out_dir, conf, state)
        m = out["training_metrics"]
        line = {f.name: float(np.asarray(getattr(m, f.name)).reshape(-1)[-1]) for f in fields(m)}
        json.dump({"chunks": i + 1, "of": n, "last": line}, open(prog, "w"))
        print("CHUNK", i + 1, "of", n, {k: round(v, 4) for k, v in line.items() if "episode" in k or "learning" in k}, flush=True)
    print("FINISHED", flush=True)
def _np_shift(q, z):
    q = np.array(q); q[..., 2] += z; return q
if __name__ == "__main__":
    try: main()
    except Exception: traceback.print_exc(); sys.exit(1)
