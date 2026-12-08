#!/bin/bash
# ablation.sh [names...]: A-E from v2, 30M steps each; skips finished runs, resumes partial ones.
cd "$(dirname "$0")"
declare -A X=( [A]="" [B]="+experiment.env_params.reward_params.joint_torque_coeff=0.002 +experiment.env_params.reward_params.action_rate_coeff=1.5" [C]="+traj_z_offset=0.015" [D]="experiment.env_params.reward_params.qvel_w_sum=0.5" [E]="+experiment.env_params.reward_params.grf_coeff=1.0" )
BASE="+experiment.env_params.reward_params.joints_for_mimic=[root,hip_flexion_r,hip_adduction_r,hip_rotation_r,knee_angle_r,ankle_angle_r,hip_flexion_l,hip_adduction_l,hip_rotation_l,knee_angle_l,ankle_angle_l] experiment.env_params.reward_params.qpos_w_exp=20.0"
for n in ${@:-A B C D E}; do
  o=outputs/abl_$n; grep -q FINISHED abl_$n.log 2>/dev/null && continue
  for try in 1 2 3; do
    while [ "$(cat /sys/class/power_supply/A*/online)" != 1 ] && [ "$(cat /sys/class/power_supply/BAT*/capacity)" -lt 40 ]; do sleep 30; done
    env -u PYTHONPATH JAX_PLATFORMS=${PLATFORM:-cuda} MUJOCO_GL=egl XLA_PYTHON_CLIENT_PREALLOCATE=false ${PY:-python} experiment_ft.py +init_pkl=outputs/skel_mimic_v2_300m/PPOJax_saved.pkl hydra.run.dir=$o experiment.total_timesteps=${TOTAL:-30e6} +chunk=${CHUNK:-10e6} $BASE ${X[$n]} $EXTRA >> abl_$n.log 2>&1 &
    pid=$!; zero=0   # watchdog: a suspend leaves the GPU run hung at 0% utilisation
    while kill -0 $pid 2>/dev/null; do
      sleep 20; u=$(nvidia-smi --query-gpu=utilization.gpu --format=csv,noheader,nounits 2>/dev/null)
      [ "${u:-0}" -lt 5 ] && zero=$((zero+1)) || zero=0
      [ $zero -ge 45 ] && { echo "WATCHDOG kill $n $(date)" >> ablation_run.log; kill -9 $pid; }
    done; wait $pid
    grep -q FINISHED abl_$n.log && break; sleep 20
  done
done
echo QUEUE_DONE >> ablation_queue.log
