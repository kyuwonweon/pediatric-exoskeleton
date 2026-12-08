""" Python model of the real exo controller to drive the Mujoco hip model
Exo controller math: torque = K(theta_ref-theta_actual)-B*(vel_actual)

Mujoco applies this torque and gives the next angle and speed for the ExoController
"""

import numpy as np

EXTENSION, FLEXION = 0, 1
EPS_POS = 10.0          # deg, hard-coded in the firmware's Extension/Flexion states
SM_RATE = 50.0          # Hz, the board's controller timer
VEL_NOISE = 10.0        # deg/s, std of the drive velocity the board switches on
TAU_MAX = 8.0 * 1.04    # Nm, 8 A drive current limit times Kt * gear (0.13 Nm/A * 8)


def _pair(v):
    return tuple(v) if np.ndim(v) else (v, v)


class ExoController:
    def __init__(self, q_ext, q_flex, K, B, dt, vel_tresh=10.0, start_state=FLEXION, torque_scale=1.0,
                 sm_rate=SM_RATE, vel_noise=VEL_NOISE, seed=0):
        self.q_des = (q_ext, q_flex)
        self.K, self.B, self.dt = _pair(K), _pair(B), _pair(dt)
        self.vel_tresh = vel_tresh
        self.start_state = start_state
        self.torque_scale = torque_scale  # delivered / commanded torque; the id2 log shows about 0.865
        self.sm_period, self.vel_noise = 1.0 / sm_rate, vel_noise  # vel_noise=0 gives a clean, deterministic check
        self.rng = np.random.default_rng(seed)

    def start(self, t, q):
        """Enable the controller at time t with the joint at q (deg); the target starts where the joint is."""
        self.segments = []  # queued curves: (t0, T, q_from, q_to)
        self.q_last, self.t_free = q, t
        self.t_check = t
        self._enter(self.start_state, t)

    def _enter(self, state, t):
        self.state = state
        t0 = max(t, self.t_free)
        q_to = self.q_des[state]
        self.segments.append((t0, self.dt[state], self.q_last, q_to))
        self.q_last, self.t_free = q_to, t0 + self.dt[state]

    def start_from_log(self, t_log, theta_des, q):
        """start() lined up with a log that began mid-curve (the USB logger started after the drive was enabled).

        Tries curve start times up to dt before the first sample, from the joint angle or from the other state's
        target, and keeps the one whose target best matches the logged theta_des over the first dt. Queued curves
        chain end to end, so a start that is off by 0.1 s would otherwise stay 0.1 s off for the whole trial.
        """
        T = self.dt[self.start_state]
        w = t_log - t_log[0] <= T
        if abs(theta_des[1] - theta_des[0]) < 1e-3:  # target not moving yet: the log began before the first curve
            self.start(0.0, q)
            return 0.0
        best = None
        for q_from in (q, self.q_des[1 - self.start_state]):
            for lead in np.arange(0.0, T, 0.005):
                self.start(-lead, q_from)
                e = np.mean([(self.target(tt) - th) ** 2 for tt, th in zip(t_log[w] - t_log[0], theta_des[w])])
                if best is None or e < best[0]:
                    best = (e, lead, q_from)
        self.start(-best[1], best[2])
        return best[1]

    def follow_switches(self):
        """Turn off the state machine's own switching; the caller then switches with enter() (logged switch times)."""
        self.t_check = np.inf

    def enter(self, state, t):
        """Switch to state at time t as if the state machine had fired: queue its target curve."""
        self._enter(state, t)

    def target(self, t):
        """Where the drive's target angle is at time t (deg)."""
        while len(self.segments) > 1 and t >= self.segments[0][0] + self.segments[0][1]:
            self.segments.pop(0)
        t0, T, a, b = self.segments[0]
        s = min(max((t - t0) / T, 0.0), 1.0)
        return a + (b - a) * (10 * s**3 - 15 * s**4 + 6 * s**5)

    def step(self, t, q, qd):
        """One control tick: q in deg, qd in deg/s. Returns the joint torque (Nm)."""
        if t >= self.t_check:
            self.t_check += self.sm_period
            v = qd + self.rng.normal(0.0, self.vel_noise) if self.vel_noise else qd
            if self.state == EXTENSION and q <= self.q_des[EXTENSION] + EPS_POS and v <= self.vel_tresh:
                self._enter(FLEXION, t)
            elif self.state == FLEXION and q >= self.q_des[FLEXION] - EPS_POS and v <= self.vel_tresh:
                self._enter(EXTENSION, t)
        self.q_ref = self.target(t)
        tau = self.K[self.state] * (self.q_ref - q) - self.B[self.state] * qd
        return float(np.clip(self.torque_scale * tau, -TAU_MAX, TAU_MAX))
