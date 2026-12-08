# Data

Data is not stored in git. Everything that reads data looks in this folder by default.

## Reznick et al. 2021 walking dataset (needed for most things)

1. Download `Normalized.mat` from the [Reznick et al. 2021 dataset](https://doi.org/10.6084/m9.figshare.c.5175254).
2. Put it at `data/reznick/Normalized.mat`, or set `REZNICK_MAT=/path/to/Normalized.mat`.

Used by: the controller's model fitting and estimator evaluation (`kinematic_control`), the virtual bench
(`sim/virtual_bench`) and the RL walker's reference motion (`sim/rl_wearer/hip_check/rez/stream.py`).

## Hardware logs (optional, only to refit the exo arm model)

`sim/exo_model/analysis/*` and `fit_plant.py` read bench logs from `sim/exo_model/usb_logs/`, recorded with
`sim/exo_model/usb_logger.py`. These logs and the treadmill ROS bags are not published.
