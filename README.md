# Pediatric Hip Exoskeleton: Gait-Phase Control

Control software for a lower-limb pediatric hip exoskeleton for children with cerebral palsy,
developed at the Shirley Ryan AbilityLab.

The main piece is a **gait-phase controller**. It estimates where the wearer is in the stride from
the hip angle alone, then applies the hip torque a healthy hip produces at that point in the stride.

**Project write-up:** [kyuwonweon.github.io/projects/exoskeleton](https://kyuwonweon.github.io/projects/exoskeleton/)

```
thigh angle ─► phase estimate ─► torque map ─► safety layer ─► motor board
  (50 Hz)      (phase portrait)  (Reznick 2021)  (caps, limits)  (CubeMars AKE60-8)
```

---

## How it works

1. **Phase estimation.** Thigh angle plotted against its integral traces a circle each stride.
   The angle around that circle is the gait phase (Villarreal & Gregg 2016; Quintero et al. 2018):

   $$\phi = \operatorname{atan2}\left(\int (\theta - \bar\theta)\,dt,\; \theta - \bar\theta\right)$$

2. **Torque map.** Phase is mapped to normal human hip torque, fit to the Reznick et al. 2021
   walking dataset, and scaled to a set peak.
3. **Safety.** Torque cap, rate limit, joint stops and a sensor-jump check. A fault zeroes the command.
4. **Motor boards.** Custom MicroPython controllers on each leg receive torque commands and drive
   the motors.

Steps 1–3 run in a ROS 2 node on the PC and stream commands to the boards over Wi-Fi at about 50 Hz.

![Phase portrait estimator](kinematic_control/docs/diagrams/phase_portrait_system.png)

An EKF estimator (phase, phase rate, stride length, incline) is also implemented in
`kinematic_control/kinematic_control/estimation/ekf/` and was checked on dataset subjects it never
saw. The phase portrait estimator is the one used on hardware.

---

## Results

**Treadmill walking test** (right hip, assist off → on → off, torque capped at 0.5 Nm for safety):

- Applied torque lands within **~15 ms** of the human torque pattern.
- Assist adds **+0.23 J per stride**, turning the motor from about −0.20 J of drag into +0.03 J of help.

**Virtual bench** (recorded walking from 10 people run through the actual controller code, with a 70 ms motor delay):

| Setting | Hip muscle positive work vs no exo |
|---|---|
| Exo worn, motor off | +1.8% |
| 0.5 Nm (walking-test setting) | +0.9% |
| 1 Nm | ≈ 0 |
| 2 Nm (design max) | **−1.9%** (10/10 people) |
| 2 Nm, wrong timing | +5.5% |

The benefit comes from timing: the same torque applied half a stride late makes things worse.

**Simulated wearer** (RL-trained torque-driven skeleton walking with the actual controller code in the loop, 70 ms motor delay):

- Its joint torques match the measured ones of the subject it imitates (right leg: hip r = 0.96, ankle 0.97, knee 0.78).
- The phase estimate runs **31 ± 20 ms** ahead of the true phase; the assist peaks **52 ms** after the hip's own push-off peak.
- Hip positive work per stride vs exo worn with motor off: **−1.5% / −1.2%** (right/left) at 2 Nm.

**Back-EMF and inertia feedforward** (earlier Novanta Everest drive setup): back-EMF feedforward
halved the braking current during hand rotation, and adding inertia feedforward cut current
by a further ~15% on a sinusoidal trajectory.

---

## Repository layout

| Path | What it is |
|---|---|
| `kinematic_control/` | Gait-phase controller (plain Python; ROS 2 only in `ros/`) |
| `kinematic_control/kinematic_control/estimation/` | Phase portrait and EKF phase estimators |
| `kinematic_control/kinematic_control/torque_map.py` | Phase → hip torque map |
| `kinematic_control/kinematic_control/safety.py` | Torque cap, rate limit, joint stops, sensor-jump check |
| `kinematic_control/kinematic_control/ros/` | Live ROS 2 controller node and torque sender |
| `kinematic_control/kinematic_control/models/` | Fitted gait, phase-lookup and torque models (JSON) |
| `kinematic_control/tests/` | Unit tests for estimators, torque map, safety and sender |
| `firmware/id1/`, `firmware/id2/` | MicroPython firmware as it runs on the left (id1) and right (id2) boards, including the `ctrlPhaseTorque` controller |
| `firmware/tests/` | Desktop test of `ctrlPhaseTorque` with a fake `pyb` |
| `scripts/` | ROS 2 bridges between the boards and ROS topics (Wi-Fi UDP/TCP and CAN-over-IP) |
| `launch/` | ROS 2 launch files for the CubeMars CAN setup |
| `micropython_logger/` | ROS 2 package modules: parameters, controller configs, reconfigure |
| `config/`, `multiplot/` | PlotJuggler layouts for live plotting |
| `sim/exo_model/` | MuJoCo model of the exo arm, fitted to bench logs; board tools and USB logger |
| `sim/virtual_bench/` | Recorded walking from 10 people run through the controller code |
| `sim/rl_wearer/` | RL-trained skeleton (LocoMuJoCo) walking with the exo and controller in the loop |
| `sim/devices/HipExo/` | Earlier hip exo device model for MyoAssist |
| `data/` | Where datasets go (not in git), see `data/README.md` |
| `docs/` | Notes on the CAN bench setup |

---

## Getting started

Tested on Ubuntu 24.04 with ROS 2 Kilted and Python 3.12.

```bash
mkdir -p ~/exo_ws/src && cd ~/exo_ws/src
git clone https://github.com/kyuwonweon/pediatric-exsoskeleton.git
cd ~/exo_ws && colcon build && source install/setup.bash
```

Most steps need the Reznick et al. 2021 walking dataset: download `Normalized.mat` and put it at
`data/reznick/Normalized.mat`, or set `REZNICK_MAT` to its path (details in [`data/README.md`](data/README.md)).

The commands below run from the repository root unless a `cd` is shown.

### 1. Controller

**Unit tests** (no hardware or dataset needed; `pip install numpy pytest`):

```bash
cd kinematic_control && python -m pytest tests
```

**Evaluate the phase estimator** on held-out dataset subjects (this also refits and saves the phase lookup):

```bash
cd kinematic_control && python -m kinematic_control.estimation.phase_portrait
```

**Live controller.** Start the board bridge with the phase-torque controller, then the phase node. The node only
computes by default; it sends torque only when `send` is true:

```bash
ros2 launch micropython_logger cubemars_can.launch.py ctrl:=PhaseTorque
cd kinematic_control && python -m kinematic_control.ros.phase_controller_node --ros-args -p peak_Nm:=0.5 -p send:=false
```

The node publishes `/phase_ctrl/left` and `/phase_ctrl/right` with hip angle, phase, desired and safe torque, and
fault flags. The full message layout is in the docstring of `phase_controller_node.py`. Enable the board-side
controller and its torque cap (`max_torque_Nm`, 0.1–2 Nm) from rqt.

> **Safety:** enable `send` only with the exo on a bench or with a trained operator present,
> and start with a low `peak_Nm`.

### 2. Firmware

`firmware/id1` (left, CAN node 1) and `firmware/id2` (right, CAN node 2) are full copies of the files on each
Portenta board. They differ in `params.json`, `config.py`, `boot.py`, `main.py` and a few drivers, so always copy
the folder that matches the board.

**Desktop test** of the phase-torque controller (no board needed):

```bash
python3 firmware/tests/test_ctrl_phase_torque.py firmware/id1 firmware/id1
python3 firmware/tests/test_ctrl_phase_torque.py firmware/id2 firmware/id2
```

**Check a board against the repo** (read-only, no reset; `pip install pyserial`):

```bash
python3 sim/exo_model/tools/board_hash.py firmware/id2 /dev/ttyACM0
```

**Upload.** The board mounts as a USB drive: back up its current files first, then copy the matching folder's
contents onto it and reset the board. Run `board_hash.py` again afterwards to confirm every file matches.

### 3. Simulation

Two Python environments are used: one for the exo model and virtual bench, one for the RL walker (JAX).

```bash
python3 -m venv ~/venvs/exo_sim && ~/venvs/exo_sim/bin/pip install -r sim/requirements-bench.txt
```

#### Exo arm model (`sim/exo_model/`)

`exo_bench.xml` is the exo arm (motor, arm, cuff) with inertia, friction and motor delay fitted to bench logs
(`exo_bench_validation.png`). Refitting needs the bench logs, which are not published:

```bash
cd sim/exo_model
~/venvs/exo_sim/bin/python fit_plant.py plant_params.npz usb_logs/<bench logs>.csv    # fit inertia, friction, gravity
~/venvs/exo_sim/bin/python build_exo_bench.py plant_params.npz exo_bench.xml           # write the MuJoCo model
~/venvs/exo_sim/bin/python validate_exo_bench.py exo_bench.xml <bench npz dir> check.png   # compare with the logs
```

#### Virtual bench (`sim/virtual_bench/`)

Feeds each person's recorded hip angle through the real controller code (50 Hz, 70 ms delay), subtracts the exo
torque and arm load from their measured hip torque, and reports the change in hip positive work.

```bash
cd sim/virtual_bench
~/venvs/exo_sim/bin/python virtual_bench_final.py     # -> results/summary_final.txt (a few minutes)
~/venvs/exo_sim/bin/python vb_video.py --subj AB05 --speed 1.0 --peak 2   # optional video
```

#### RL walker (`sim/rl_wearer/`)

A torque-driven skeleton trained with PPO to imitate Reznick subject AB01, then walked with the exo attached and
the controller reading its hip angle. The final trained walker is included
(`outputs/rez_S8/PPOJax_saved.pkl`), so training is optional.

**Setup** (NVIDIA GPU needed for training; rollouts run on CPU). LocoMuJoCo is installed from source at the
commit in `LOCOMUJOCO_COMMIT`, with the reward changes in `locomujoco_reward.patch` (foot-force, joint-torque,
speed and ground-force terms, and a fix that drops the root x/y position from the pose reward):

```bash
python3 -m venv ~/venvs/locomujoco && source ~/venvs/locomujoco/bin/activate
git clone https://github.com/robfiras/loco-mujoco.git ~/loco-mujoco
cd ~/loco-mujoco && git checkout $(cat <repo>/sim/rl_wearer/LOCOMUJOCO_COMMIT)
git apply <repo>/sim/rl_wearer/locomujoco_reward.patch && pip install -e .
pip install -r <repo>/sim/rl_wearer/requirements.txt
export WANDB_MODE=offline MUJOCO_GL=egl XLA_PYTHON_CLIENT_PREALLOCATE=false
```

If your shell sources ROS, prefix the Python commands with `env -u PYTHONPATH` so ROS packages don't leak into
the environment. Shell scripts use `$PY` as the Python to run (default `python`).

**Reference data** (once): build AB01's continuous recording from the dataset.

```bash
cd sim/rl_wearer/hip_check/rez && python stream.py      # -> ab01.npz
```

`ik_lean0.npz` (skeleton fitted to AB01's markers) and the training references `foot_ref.npy`, `tau_ref.npy` and
`exo_ref.npy` are included; `ik.py` and the `make_*_ref.py` scripts regenerate them.

**Exo tests on the trained walker** (60 s each, CPU, a few minutes per run). `MODE` is `none` (no exo), `ideal`
(torque map on the reference phase clock) or `pipe` (the real controller pipeline, 50 Hz, 70 ms delay); the last
`1` adds the exo arm's inertia:

```bash
cd sim/rl_wearer/hip_check/rez
P=../../outputs/rez_S8/PPOJax_saved.pkl; O=../exo/frozen; mkdir -p $O
JAX_PLATFORMS=cpu python roll_exo.py $P $O/S8_none_0.npz 6000 none 0
JAX_PLATFORMS=cpu python roll_exo.py $P $O/S8_pipe_0.npz 6000 pipe 0 1      # exo worn, motor off
JAX_PLATFORMS=cpu python roll_exo.py $P $O/S8_pipe_2.npz 6000 pipe 2 1      # 2 Nm
JAX_PLATFORMS=cpu python roll_exo.py $P $O/S8_ideal_2.npz 6000 ideal 2 1    # 2 Nm, perfect timing
SIM_UNCAP=1 JAX_PLATFORMS=cpu python roll_exo.py $P $O/S8_pipe_5.npz 6000 pipe 5 1   # above the 2 Nm firmware cap (sim only)
python judge.py $O/S8_none_0.npz                                            # gait check vs AB01
```

**Results and figures** (from `sim/rl_wearer/hip_check/exo`; outputs go to `media/`):

```bash
cd sim/rl_wearer/hip_check/exo && mkdir -p media
python exo_metrics.py frozen/metrics_S8.npz none=frozen/S8_none_0.npz motor_off=frozen/S8_pipe_0.npz 2Nm=frozen/S8_pipe_2.npz
python portfolio_figs.py     # simulated vs measured joint torques; phase tracking and assist timing
python timing_fig.py         # phase error histogram and hip/exo power over the stride
W=640 H=480 JAX_PLATFORMS=cpu python render_exo.py ../../outputs/rez_S8/PPOJax_saved.pkl frozen/S8_pipe_2.npz media/walk_2Nm.mp4 0 10 exo
```

Reference outputs of `exo_metrics.py` are in `results/`.

**Training from scratch** (optional, about 8 GPU-hours on a laptop RTX 500). Each step starts from the previous
step's policy; scripts resume if rerun.

| Step | Command (from `sim/rl_wearer/`) | Steps |
|---|---|---|
| 1. Base walker | copy `conf_skel_v2.yaml` into the LocoMuJoCo clone's `examples/training_examples/jax_rl_mimic/`, run `python experiment.py --config-name conf_skel_v2` there, copy its output to `outputs/skel_mimic_v2_300m/` | 300M |
| 2. Leg-joint pose reward | `./ablation.sh A` | 30M |
| 3. Switch to AB01 motion | `./rez.sh` | 30M |
| 4. Foot-force + hip-torque reward | `./rezFT.sh` | 10M |
| 5. Ankle/knee weights, ground-force cap, speed | `./rezS2.sh` | 10M |
| 6–9. Final tuning | `tune.sh` runs below | 30M + 3×10M |

```bash
P=experiment.env_params.reward_params
W="+$P.joint_tau_w=1.0 +$P.grf_coeff=1.0 +$P.grf_threshold=1.25 +$P.root_vx_w=0.5 +$P.root_vx_exp=40.0"
TOT=30e6 ./tune.sh rez_S5 outputs/rez_S2/PPOJax_saved.pkl "$W +$P.qpos_joint_weights={ankle_angle_r:3.0,ankle_angle_l:3.0,knee_angle_r:2.0,knee_angle_l:2.0}"
./tune.sh rez_S6 outputs/rez_S5/PPOJax_saved.pkl "$W +$P.qpos_joint_weights={ankle_angle_r:3.0,ankle_angle_l:3.0,knee_angle_r:2.0,knee_angle_l:2.0,hip_rotation_r:2.0,hip_rotation_l:2.0}"
./tune.sh rez_S7 outputs/rez_S6/PPOJax_saved.pkl "$W +$P.qpos_joint_weights={ankle_angle_r:3.0,ankle_angle_l:3.0,knee_angle_r:2.0,knee_angle_l:2.0,hip_rotation_r:2.0,hip_rotation_l:4.0}"
FMW=1.0 ./tune.sh rez_S8 outputs/rez_S7/PPOJax_saved.pkl "$W +$P.qpos_joint_weights={ankle_angle_r:3.0,ankle_angle_l:3.0,knee_angle_r:2.0,knee_angle_l:2.0,hip_rotation_r:2.0,hip_rotation_l:4.0}"
```

`tune.sh` evaluates each run against the pass limits in `rezS2_limits.txt` and writes `<run>_eval.txt`.
To let the walker adapt to the exo, add `+exo_peak=2.0 +$P.joint_tau_include_applied=true` to a `tune.sh` run.

**Limits.** The skeleton is torque-driven (no muscles) and the policy is frozen during exo tests unless adapted,
so the simulation checks assist timing and hip work, not metabolic benefit. Its heel strike is harsher than the
recording's (box-shaped foot).

---

## Acknowledgements

The board firmware, ROS bridges and CAN bench setup build on lab code by Lorenzo Vianello
(Shirley Ryan AbilityLab), which I ported from ROS 1 to ROS 2 and extended.

## References

- Villarreal & Gregg, "Unified phase variables of relative degree two for human locomotion," *IEEE EMBC*, 2016.
- Quintero, Villarreal, Lambert, Kapp & Gregg, "Continuous-Phase Control of a Powered Knee-Ankle Prosthesis: Amputee Experiments Across Speeds and Inclines," *IEEE Transactions on Robotics*, 2018.
- Reznick et al., "Lower-limb kinematics and kinetics during continuously varying human locomotion," *Scientific Data*, 2021.
