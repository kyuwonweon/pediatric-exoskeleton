#!/bin/bash
# step 2: rez_FT + ankle/knee qpos weights + total-vertical-GRF cap + forward-speed term, 10M from rez_FT
cd "$(dirname "$0")"
P=experiment.env_params.reward_params
BASE="+$P.joints_for_mimic=[root,hip_flexion_r,hip_adduction_r,hip_rotation_r,knee_angle_r,ankle_angle_r,hip_flexion_l,hip_adduction_l,hip_rotation_l,knee_angle_l,ankle_angle_l] $P.qpos_w_exp=20.0"
F="+$P.foot_f_w=0.5 +$P.foot_f_exp=10.0 +$P.foot_m_w=0.5 +$P.foot_m_exp=300.0 +$P.foot_ref_path=$PWD/foot_ref.npy +$P.joint_tau_w=1.0 +$P.joint_tau_exp=5.0 +$P.joint_tau_ref_path=$PWD/tau_ref.npy"
S2="+$P.qpos_joint_weights={ankle_angle_r:3.0,ankle_angle_l:3.0,knee_angle_r:2.0,knee_angle_l:2.0} +$P.grf_coeff=1.0 +$P.grf_threshold=1.25 +$P.root_vx_w=0.5 +$P.root_vx_exp=40.0"
r=${RUN:-rez_S2}; SEED=${SEED:-}
for try in 1 2; do
  grep -q FINISHED $r.log 2>/dev/null && break
  timeout 2400 env -u PYTHONPATH JAX_PLATFORMS=cuda MUJOCO_GL=egl XLA_PYTHON_CLIENT_PREALLOCATE=false ${PY:-python} experiment_rez.py +init_pkl=outputs/rez_FT/PPOJax_saved.pkl hydra.run.dir=outputs/$r experiment.total_timesteps=10e6 +chunk=10e6 $BASE $F $S2 $SEED >> $r.log 2>&1
done
echo REZS2_DONE
