import math

from lib.Controllers.ctrlSMWalking import CtrlSMWalking


# Wire indices must match GuiCubeMarsSMMultiAct.cfg and can_sm_profiles.py.
ACTIVITIES = ("OW", "StairsAsc", "StairsDesc", "RampAsc", "RampDesc", "StS")


class CtrlSMMultipleAct(CtrlSMWalking):
    """CubeMars two-state cycle with activity changes at phase boundaries.

    Controller block: enable, starting_state, activity, Extension[5],
    Flexion[5], velocity threshold, force threshold, reserved[5].
    Together with the factory header and calibration flags: 25 floats.
    """

    LOG_NAME = "CubeMarsSMMultipleAct"

    def __init__(self, robot, file_name, ctrl_name, device_params, decorator=False):
        super().__init__(robot, file_name, ctrl_name, device_params, decorator=decorator)
        # Allowed q_eq windows [min, max] in joint degrees, from params.json (no defaults here).
        cfg = self.params[ctrl_name]
        self.extension_q_eq_range = (float(cfg["extension_q_eq_range"][0]), float(cfg["extension_q_eq_range"][1]))
        self.flexion_q_eq_range = (float(cfg["flexion_q_eq_range"][0]), float(cfg["flexion_q_eq_range"][1]))

    def init_states(self):
        super().init_states()
        self.activity = 0
        self.pending_activity = 0
        self.profiles = [None] * len(ACTIVITIES)

    def _validate_profile(self, profile):
        if len(profile) != 12 or not all(math.isfinite(value) for value in profile):
            return False
        extension, flexion = profile[0], profile[5]
        ext_range, flex_range = self.extension_q_eq_range, self.flexion_q_eq_range
        if (not ext_range[0] <= extension <= ext_range[1]
                or not flex_range[0] <= flexion <= flex_range[1]
                or flexion <= extension):
            return False
        limits = getattr(self.robot, "position_limits", None)
        if limits is not None and (extension < limits[0] or flexion > limits[1]):
            return False
        for offset in (0, 5):
            if not 0 <= profile[offset + 1] <= 2:
                return False
            if not 0 < profile[offset + 2] <= 10:
                return False
            if not 0 <= profile[offset + 3] <= 3 or not 0 <= profile[offset + 4] <= 0.5:
                return False
        return 5 <= profile[10] <= 30 and 0 <= profile[11] <= 50

    def _apply_profile(self, activity):
        # Direct assignment avoids constructing/slicing state lists in the
        # controller timer callback, where an activity change is committed.
        profile = self.profiles[activity]
        for index in range(2):
            state = self.states[self.states_order[index]]
            offset = index * 5
            state.q_des = profile[offset]
            state.qdot_des = profile[offset + 1]
            state.dt = profile[offset + 2]
            state.K = profile[offset + 3]
            state.B = profile[offset + 4]
            state.eps_vel = profile[10]
            state.Fz_tresh = profile[11]

    def set_params_ctrl(self, params, index):
        enabled = params[index]
        starting_state = params[index + 1]
        activity_value = params[index + 2]
        if enabled not in (0.0, 1.0) or starting_state not in (-1.0, 0.0, 1.0):
            return False
        if activity_value not in tuple(range(len(ACTIVITIES))):
            return False
        activity = int(activity_value)
        profile = tuple(params[index + 3:index + 15])
        if not self._validate_profile(profile):
            print("CubeMarsSMMultipleAct rejected: invalid profile or board position limits")
            return False

        if self.run and enabled and ((activity == 5) != (self.activity == 5)):
            print("CubeMarsSMMultipleAct rejected: stop before switching into/out of StS")
            return False

        if self.run and enabled and activity == self.activity and profile != self.profiles[activity]:
            print("CubeMarsSMMultipleAct rejected: stop before editing the active profile")
            return False
        if not self.robot.calibrate(params, index + self.dim_ctrl_input_msg):
            return False

        self.profiles[activity] = profile
        self.pending_activity = activity
        if self.run and enabled:
            # The complete new profile is received now, but no live trajectory
            # or gain changes until the next local phase transition.
            return True

        self.run = False
        self.activity = activity
        self._apply_profile(activity)
        if enabled:
            self._start_from_state(starting_state)
        return True

    def _compute_auxiliary(self):
        if len(self.decorators) > 0:
            self.decorators[0].compute_auxiliary()
        if self.run:
            state = self.states[self.current_state]
            # Execute the initial state's handle before testing its exit guard.
            if not state.first_time and state.checkConditionForChangingState():
                next_state = state.getNextState()
                self.activity = self.pending_activity
                self._apply_profile(self.activity)
                self.current_state = next_state
                self.state_number = self.states_order.index(next_state)
        return 0.0

    def create_report(self, out, index):
        out[index + 1] = self.activity
        out[index + 2] = self.pending_activity
        out[index + 3] = 1.0 if self.run else 0.0
        return super().create_report(out, index)

    def get_params_ctrl(self):
        profile = self.profiles[self.activity]
        return [float(self.run), self.state_number, self.activity] + (list(profile) if profile is not None else [0.0] * 12)
