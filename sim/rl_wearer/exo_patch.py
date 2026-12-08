"""Exoskeleton hip torque in the MJX env: the user's torque map on the reference phase clock (make_exo_ref.py, exo_ref.npy
at peak 1 Nm, scaled by peak), written to data.qfrc_applied on hip_flexion_r/l before every env step."""
import os, numpy as np, jax.numpy as jnp
def apply(env, peak):
    tab = jnp.asarray(np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "exo_ref.npy")) * peak)
    dofs = jnp.array([int(env._model.joint(n).dofadr[0]) for n in ("hip_flexion_r", "hip_flexion_l")])
    orig_pre = env._mjx_simulation_pre_step
    def pre(model, data, carry, traj=None):
        model, data, carry = orig_pre(model, data, carry, traj)
        i = carry.traj_state.subtraj_step_no % tab.shape[0]
        return model, data.replace(qfrc_applied=jnp.zeros_like(data.qfrc_applied).at[dofs].set(tab[i])), carry
    env._mjx_simulation_pre_step = pre
    return tab, dofs
