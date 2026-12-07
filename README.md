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
| `kinematic_control/kinematic_control/sim/` | Offline replay and animation of the phase portrait |
| `kinematic_control/kinematic_control/models/` | Fitted gait, phase-lookup and torque models (JSON) |
| `kinematic_control/tests/` | Unit tests for estimators, torque map, safety and sender |
| `exoskeleton_firmware/` | MicroPython firmware for the motor boards (controllers, CAN, Wi-Fi reporting) |
| `scripts/` | ROS 2 bridges between the boards and ROS topics (Wi-Fi UDP/TCP and CAN-over-IP) |
| `launch/` | ROS 2 launch files for the CubeMars CAN setup |
| `micropython_logger/` | ROS 2 package modules: parameters, controller configs, reconfigure |
| `sim/` | MuJoCo model of the hip exo |
| `config/`, `multiplot/` | PlotJuggler layouts for live plotting |
| `docs/` | Notes on the CAN bench setup |

---

## Getting started

Requires Ubuntu with ROS 2, plus `numpy` and `pytest` (`h5py` to read the dataset, `matplotlib` for plots).

```bash
mkdir -p ~/exo_ws/src && cd ~/exo_ws/src
git clone https://github.com/kyuwonweon/pediatric-exoskeleton.git
cd ~/exo_ws && colcon build && source install/setup.bash
```

The walking dataset is not stored in git. Download `Normalized.mat` from the
[Reznick et al. 2021 dataset](https://doi.org/10.6084/m9.figshare.c.5175254). The scripts read it from
`~/Desktop/projects/final/data/reznick/Normalized.mat` by default (`DEFAULT_PATH` in `data_loader.py`).

**Run the unit tests** (no hardware or dataset needed):

```bash
cd ~/exo_ws/src/pediatric-exoskeleton/kinematic_control
python -m pytest tests
```

**Evaluate the phase estimator** on held-out dataset subjects (this also refits and saves the phase lookup):

```bash
python -m kinematic_control.estimation.phase_portrait
```

**Live controller.** Start the board bridge, then the phase controller. The controller only
computes by default; it sends torque only when `send` is true:

```bash
ros2 launch micropython_logger cubemars_can.launch.py
python -m kinematic_control.ros.phase_controller_node --ros-args -p peak_Nm:=0.5 -p send:=false
```

The node publishes `/phase_ctrl/left` and `/phase_ctrl/right` with hip angle, phase, desired and
safe torque, and fault flags. The full message layout is in the docstring of `phase_controller_node.py`.

> **Safety:** enable `send` only with the exo on a bench or with a trained operator present,
> and start with a low `peak_Nm`.

---

## Acknowledgements

The board firmware, ROS bridges and CAN bench setup build on lab code by Lorenzo Vianello
(Shirley Ryan AbilityLab), which I ported from ROS 1 to ROS 2 and extended.

## References

- Villarreal & Gregg, "Unified phase variables of relative degree two for human locomotion," *IEEE EMBC*, 2016.
- Quintero, Villarreal, Lambert, Kapp & Gregg, "Continuous-Phase Control of a Powered Knee-Ankle Prosthesis: Amputee Experiments Across Speeds and Inclines," *IEEE Transactions on Robotics*, 2018.
- Reznick et al., "Lower-limb kinematics and kinetics during continuously varying human locomotion," *Scientific Data*, 2021.
