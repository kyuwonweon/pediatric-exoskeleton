#!/bin/bash
# tune.sh RUN INIT_PKL "EXTRA hydra overrides": rez_FT reward + EXTRA, 10M from INIT, then 60 s eval -> RUN_eval.txt
# EXTRA replaces the step-2 terms entirely (give qpos_joint_weights, grf_*, root_vx_* explicitly).
cd "$(dirname "$0")"; r=$1; init=$2; X=$3
ls /sys/class/power_supply/A*/online >/dev/null 2>&1 && { [ "$(cat /sys/class/power_supply/A*/online)" = 1 ] || { echo "plug in the charger"; exit 1; }; }
P=experiment.env_params.reward_params
BASE="+$P.joints_for_mimic=[root,hip_flexion_r,hip_adduction_r,hip_rotation_r,knee_angle_r,ankle_angle_r,hip_flexion_l,hip_adduction_l,hip_rotation_l,knee_angle_l,ankle_angle_l] $P.qpos_w_exp=20.0"
F="+$P.foot_f_w=${FFW:-0.5} +$P.foot_f_exp=${FFE:-10.0} +$P.foot_m_w=${FMW:-0.5} +$P.foot_m_exp=300.0 +$P.foot_ref_path=$PWD/foot_ref.npy +$P.joint_tau_ref_path=$PWD/tau_ref.npy +$P.joint_tau_exp=5.0"
echo "$r from $init : $X" > $r.cmd
for try in 1 2; do
  grep -q FINISHED $r.log 2>/dev/null && break
  $INHIBIT timeout ${TMO:-2400} env -u PYTHONPATH JAX_PLATFORMS=cuda MUJOCO_GL=egl XLA_PYTHON_CLIENT_PREALLOCATE=false ${PY:-python} experiment_rez.py +init_pkl=$init hydra.run.dir=outputs/$r experiment.total_timesteps=${TOT:-10e6} +chunk=10e6 $BASE $F $X >> $r.log 2>&1
done
[ -f outputs/$r/PPOJax_saved.pkl ] || { echo "training failed"; exit 1; }
cd hip_check/rez; P=${PY:-python}
env -u PYTHONPATH JAX_PLATFORMS=cpu MUJOCO_GL=egl $P roll_rez.py ../../outputs/$r/PPOJax_saved.pkl roll_$r.npz 6000 > roll_$r.log 2>&1 || { echo "rollout failed"; exit 1; }
{ grep -a -c "absorbing True" roll_$r.log | sed 's/^/FALLS /'; env -u PYTHONPATH $P ev.py roll_$r.npz | tail -2; env -u PYTHONPATH $P ev2.py roll_$r.npz | tail -6; env -u PYTHONPATH $P ev3.py -1 1 roll_$r.npz | tail -4; env -u PYTHONPATH $P judge.py roll_$r.npz; } > ../../${r}_eval.txt 2>&1
cat ../../${r}_eval.txt
