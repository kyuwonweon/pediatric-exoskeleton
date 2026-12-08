import time

import micropython                                  # type: ignore
from micropython import const                       # type: ignore
import pyb                                          # type: ignore
import json
import math

from lib.config import DeviceParameters
from lib.Robots.RobotInterface import Robot
from lib.Controllers.ControllerInterface import Controller
from lib.Controllers.SM_states.EarlySwingState import EarlySwingState
from lib.Controllers.SM_states.ExtensionState import ExtensionState
from lib.Controllers.SM_states.FlexionState import FlexionState
from lib.Controllers.SM_states.LateSwingState import LateSwingState
from lib.Controllers.SM_states.StanceState import StanceState


class _CtrlSMWalkingBase(Controller):
    """
    Shared walking state-machine plumbing.

    CAN command layout inside the controller block:
        0: enable_controller
        1: starting_state (-1 means use this controller's default)
        2..: state parameters in states_order, then thresholds
    """

    DEFAULT_START_STATE = None
    LOG_NAME = "SMWalking"

    def __init__(
        self,
        robot: Robot,
        file_name,
        ctrl_name: str,
        device_params: DeviceParameters,
        decorator=False,
    ) -> None:
        super().__init__(robot, file_name, ctrl_name, device_params=device_params, decorator=decorator)

        self.K = self.params[ctrl_name]['K']
        self.B = self.params[ctrl_name]['B']
        self.startup_flag = True
        self.t2 = 0
        self.count = 0

        self.eq_angle = self.params[ctrl_name]["eq_angle"]
        self.eq_velocity = 0.0
        self.t0 = time.ticks_ms() / 1000

        self.init_states()
        self.en()

    def init_states(self) -> None:
        raise NotImplementedError

    def restart_states(self):
        for state_name in self.states_order:
            self.states[state_name].restart_state()

    def _state_name_from_index(self, state_index):
        try:
            state_index = int(state_index)
        except (TypeError, ValueError):
            return None

        if state_index < 0 or state_index >= len(self.states_order):
            return None
        return self.states_order[state_index]

    def _default_start_state(self):
        if self.DEFAULT_START_STATE is not None:
            return self.DEFAULT_START_STATE
        return self.states_order[0]

    def _start_from_state(self, state_index):
        self.restart_states()
        state_name = self._state_name_from_index(state_index)
        if state_name is None:
            state_name = self._default_start_state()

        self.current_state = state_name
        self.state_number = self.states_order.index(self.current_state)
        print(self.LOG_NAME, "starting state:", self.current_state, self.state_number)
        self.run = True

    def en(self, active=True):
        # Do not enqueue an eq_angle target here: CAN params may not be loaded yet.
        # The first motion command is sent by the selected state after a full sample arrives.
        super().en(active)

    def set_KD_parameter(self, K: float, B: float) -> None:
        if not self.K == K or not self.B == B:
            self.K = K
            self.B = B
            self.robot.set_KD_parameter(K, B)

    def _collect_state_params(self, params, index):
        state_params = {}
        i = index + 2
        for state_name in self.states_order:
            n_params = len(self.states[state_name].get_params_state())
            state_params[state_name] = params[i:i + n_params]
            i += n_params

        vel_tresh = params[i]
        i += 1
        fz_tresh = params[i]
        return state_params, vel_tresh, fz_tresh

    def _validate_state_params(self, state_params):
        return True

    def _apply_state_params(self, state_params, vel_tresh, fz_tresh):
        for state_name in self.states_order:
            self.states[state_name].set_params_state(state_params[state_name])

        print("Vel tresh: ", vel_tresh)
        print("Fz tresh: ", fz_tresh)
        for state_name in self.states_order:
            self.states[state_name].eps_vel = vel_tresh
            self.states[state_name].Fz_tresh = fz_tresh

    def set_params_ctrl(self, params: list[float], index: int) -> bool:
        enable_controller = bool(params[index + 0])
        starting_state = params[index + 1]

        if not enable_controller and self.run:
            self.run = False

        if self.run:
            print("Running, not passing params update to the states, sending them after stop")
        else:
            state_params, vel_tresh, fz_tresh = self._collect_state_params(params, index)
            if not self._validate_state_params(state_params):
                return False
            self._apply_state_params(state_params, vel_tresh, fz_tresh)

        if enable_controller and not self.run:
            self._start_from_state(starting_state)

        index += self.dim_ctrl_input_msg
        if not self.robot.calibrate(params, index):
            return False
        return True

    def get_params_ctrl(self):
        params = [
            self.run,
            self.state_number,
        ]
        for state_name in self.states_order:
            params += self.states[state_name].get_params_state()
        return params

    def create_report(self, out, index) -> int:
        out[index + 0] = self.state_number
        index += self.rep_ctrl_msg_dim
        index += self.rep_dec_msg_dim
        return self.robot.create_report(out, index)

    def _compute_des_torque(self):
        if len(self.decorators) > 0:
            return self.decorators[0].compute_des_torque()
        return self.tau_default

    def _compute_auxiliary(self) -> float:
        if len(self.decorators) > 0:
            self.decorators[0].compute_auxiliary()

        if self.run:
            if self.states[self.current_state].checkConditionForChangingState():
                self.current_state = self.states[self.current_state].getNextState()
                self.state_number = self.states_order.index(self.current_state)

        return 0.0

    def _execute_des_pose(self) -> float:
        if len(self.decorators) > 0:
            self.decorators[0].execute_des_pose()

        if self.startup_flag:
            self.states[self.current_state].handle()


class CtrlSMWalking(_CtrlSMWalkingBase):
    """
    Default CubeMars walking controller: two-state Extension/Flexion cycle.

    State index mapping reported over ReporterCAN:
        0: Extension
        1: Flexion
    """

    DEFAULT_START_STATE = "Extension"
    LOG_NAME = "SMWalking"

    def init_states(self) -> None:
        self.states = {
            "Extension": ExtensionState(self.robot),
            "Flexion": FlexionState(self.robot),
        }
        self.states_order = ["Extension", "Flexion"]
        self.current_state = self.DEFAULT_START_STATE
        self.state_number = self.states_order.index(self.current_state)

    def _validate_state_params(self, state_params):
        extension_q = state_params["Extension"][0]
        flexion_q = state_params["Flexion"][0]
        if flexion_q <= extension_q:
            print(
                "SMWalking rejected: flexion_q_eq ({}) must be greater than extension_q_eq ({})".format(
                    flexion_q,
                    extension_q,
                )
            )
            return False
        return True


class CtrlSMWalking3States(_CtrlSMWalkingBase):
    """
    Previous CubeMars walking controller kept as an alternative.

    State index mapping reported over ReporterCAN:
        0: Stance
        1: EarlySwing
        2: LateSwing
    """

    DEFAULT_START_STATE = "LateSwing"
    LOG_NAME = "SMWalking3States"

    def init_states(self) -> None:
        self.states = {
            "EarlySwing": EarlySwingState(self.robot),
            "LateSwing": LateSwingState(self.robot),
            "Stance": StanceState(self.robot),
        }
        self.states_order = ["Stance", "EarlySwing", "LateSwing"]
        self.current_state = "Stance"
        self.state_number = self.states_order.index(self.current_state)
