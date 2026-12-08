#!/bin/bash
cd "$(dirname "$0")"
P=experiment.env_params.reward_params
BASE="+$P.joints_for_mimic=[root,hip_flexion_r,hip_adduction_r,hip_rotation_r,knee_angle_r,ankle_angle_r,hip_flexion_l,hip_adduction_l,hip_rotation_l,knee_angle_l,ankle_angle_l] $P.qpos_w_exp=20.0"
o=outputs/rez_A
for try in 1 2 3; do
  grep -q FINISHED rez_A.log 2>/dev/null && break
  while [ "$(cat /sys/class/power_supply/A*/online)" != 1 ] && [ "$(cat /sys/class/power_supply/BAT*/capacity)" -lt 40 ]; do sleep 30; done
  env -u PYTHONPATH JAX_PLATFORMS=cuda MUJOCO_GL=egl XLA_PYTHON_CLIENT_PREALLOCATE=false ${PY:-python} experiment_rez.py +init_pkl=outputs/abl_A/PPOJax_saved.pkl hydra.run.dir=$o experiment.total_timesteps=30e6 +chunk=10e6 $BASE >> rez_A.log 2>&1 &
  pid=$!; zero=0
  while kill -0 $pid 2>/dev/null; do
    sleep 20; u=$(nvidia-smi --query-gpu=utilization.gpu --format=csv,noheader,nounits 2>/dev/null)
    [ "${u:-0}" -lt 5 ] && zero=$((zero+1)) || zero=0
    [ $zero -ge 45 ] && { echo "WATCHDOG kill $(date)"; kill -9 $pid; }
  done; wait $pid
done
echo REZ_DONE
