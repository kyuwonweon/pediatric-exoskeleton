import struct
import time

import micropython                                  # type: ignore
import pyb                                          # type: ignore

from lib.config import DeviceParameters
from lib.Robots.RobotInterface import Robot
from lib.Controllers.ControllerInterface import Controller


class ctrlPhaseTorque(Controller):
    """
    Applies a hip torque streamed from the PC (kinematic_control phase controller).
    The PC does all the math (phase estimate -> torque map -> safety); this controller
    only receives one number per tick and applies it, with its own last-line checks.

    Torque frame from the PC (classic CAN, 8 bytes), one per tick:
        can_id   = torque_can_base_id + can_node_id      (default 0x400 + 1 / 0x400 + 2)
        byte 0   : sequence number (wraps at 255)
        byte 1   : flags, bit 0 = torque on (0 -> apply 0 Nm)
        byte 2-3 : reserved
        byte 4-7 : little-endian float32 torque, Nm, + = flexion (robot applies joint_direction)

    Board-side checks (independent of the PC):
        - impedance off: K = B = 0, so the only torque is the streamed one
        - no frame for rx_timeout_ms  -> 0 Nm (WiFi/CAN drop, PC node stopped)
        - |torque| capped at max_torque_Nm
        - not enabled from ROS (enable flag 0) -> 0 Nm

    Select/enable from ROS like the other controllers (header in params.json). Command block:
        params[index + 0] : enable (1/0)
        params[index + 1] : max_torque_Nm   (<= 0 keeps the params.json value)
        params[index + 2] : rx_timeout_ms   (<= 0 keeps the params.json value)

    Report block (ctrl fields, ctrl_state topic data[1..]):
        0 torque received (Nm)   1 torque applied (Nm)   2 ms since last frame
        3 frames received        4 stale (1/0)            5 last sequence number
        6 max_torque_Nm          7 rx_timeout_ms

    CAN polling runs via micropython.schedule (outside the timer ISR), like ctrlTeleopCAN.
    """

    def __init__(self, robot: Robot, file_name, ctrl_name: str,
                 device_params: DeviceParameters, decorator=False) -> None:
        super().__init__(robot, file_name, ctrl_name, device_params=device_params, decorator=decorator)
        cfg = self.params[ctrl_name]
        rep = self.params["reporter"]

        self.max_torque = float(cfg["max_torque_Nm"])
        self.rx_timeout_ms = int(cfg["rx_timeout_ms"])
        node_id = int(self.params[robot.robot_name]["can_node_id"])   # 1 = left, 2 = right
        self.can_id = int(cfg.get("torque_can_base_id", 0x400)) + node_id
        self._fifo = int(cfg.get("torque_can_fifo", 1))
        self._filter_bank = int(cfg.get("torque_can_filter_bank", 16))

        # latest frame (written by _poll_can, read by the ISR; plain numbers only)
        self.tau_rx = 0.0
        self.torque_on = False
        self.tau_applied = 0.0
        self.last_seq = -1
        self.frames = 0
        self._last_rx_ms = time.ticks_ms()
        self._ever_received = False

        self._poll_scheduled = False
        self._poll_can_ref = self._poll_can      # pre-bound: schedule() must not allocate in the ISR

        self.can = self._setup_can(rep)
        print("ctrlPhaseTorque: torque can_id=0x{:03X} fifo={} bank={} max={} Nm timeout={} ms".format(
            self.can_id, self._fifo, self._filter_bank, self.max_torque, self.rx_timeout_ms))

    # ------------------------------------------------------------------
    # CAN setup (shares the robot/reporter CAN object, own filter + FIFO)
    # ------------------------------------------------------------------
    def _setup_can(self, rep):
        can = getattr(self.robot, "can", None)
        if can is None:
            print("ctrlPhaseTorque: robot has no CAN object; torque will stay 0")
            return None
        try:
            can.setfilter(self._filter_bank, pyb.CAN.RANGE, self._fifo, (self.can_id, self.can_id))
        except Exception:
            try:
                can.setfilter(self._filter_bank, pyb.CAN.MASK, self._fifo, (self.can_id, 0x7FF))
            except Exception as e:
                print("ctrlPhaseTorque filter setup failed:", e)
                return None
        return can

    # ------------------------------------------------------------------
    # Enable / disable
    # ------------------------------------------------------------------
    def en(self, active=True):
        super().en(active)                       # enables the robot if it isn't yet
        self.robot.set_KD_parameter(0.0, 0.0)    # impedance off: streamed torque only
        self.run = True

    def disable(self):
        self.run = False
        self.tau_applied = 0.0

    # ------------------------------------------------------------------
    # CAN receive: runs via micropython.schedule, NOT inside the ISR
    # ------------------------------------------------------------------
    def _poll_can(self, _=None):
        self._poll_scheduled = False
        if self.can is None:
            return
        try:
            while self.can.any(self._fifo):
                msg = self.can.recv(self._fifo, timeout=0)
                if len(msg) == 5:
                    can_id, _, _, _, payload = msg
                else:
                    can_id, _, _, payload = msg
                if can_id != self.can_id or len(payload) < 8:
                    continue                     # other frames sharing this FIFO (e.g. teleop)
                tau = struct.unpack("<f", bytes(payload[4:8]))[0]
                if tau != tau:                   # NaN -> ignore the frame
                    continue
                self.tau_rx = tau
                self.torque_on = bool(payload[1] & 0x01)
                self.last_seq = payload[0]
                self.frames += 1
                self._last_rx_ms = time.ticks_ms()
                self._ever_received = True
        except Exception as e:
            print("ctrlPhaseTorque rx error:", e)

    def _is_stale(self) -> bool:
        return (not self._ever_received or
                time.ticks_diff(time.ticks_ms(), self._last_rx_ms) > self.rx_timeout_ms)

    # ------------------------------------------------------------------
    # CtrlFactory interface
    # ------------------------------------------------------------------
    def set_params_ctrl(self, params: list[float], index: int) -> bool:
        enable = bool(params[index + 0])
        if params[index + 1] > 0:
            self.max_torque = float(params[index + 1])
        if params[index + 2] > 0:
            self.rx_timeout_ms = int(params[index + 2])

        if enable and not self.run:
            self.en()
        elif not enable and self.run:
            self.disable()

        index += self.dim_ctrl_input_msg
        if not self.robot.calibrate(params, index):
            return False
        return True

    def get_params_ctrl(self):
        return [self.run, self.max_torque, self.rx_timeout_ms]

    def create_report(self, out, index) -> int:
        out[index + 0] = self.tau_rx
        out[index + 1] = self.tau_applied
        out[index + 2] = time.ticks_diff(time.ticks_ms(), self._last_rx_ms)
        out[index + 3] = self.frames
        out[index + 4] = 1.0 if self._is_stale() else 0.0
        out[index + 5] = self.last_seq
        out[index + 6] = self.max_torque
        out[index + 7] = self.rx_timeout_ms
        index += self.rep_ctrl_msg_dim
        index += self.rep_dec_msg_dim
        return self.robot.create_report(out, index)

    # ------------------------------------------------------------------
    # Controller loop hooks: called from the timer ISR, NO heap allocation
    # ------------------------------------------------------------------
    def _compute_auxiliary(self) -> float:
        if not self._poll_scheduled:
            self._poll_scheduled = True
            try:
                micropython.schedule(self._poll_can_ref, 0)
            except RuntimeError:
                self._poll_scheduled = False
        return 0.0

    def _compute_des_torque(self) -> float:
        if not self.run or not self.torque_on or self._is_stale():
            self.tau_applied = 0.0
            return 0.0
        tau = self.tau_rx
        if tau > self.max_torque:
            tau = self.max_torque
        elif tau < -self.max_torque:
            tau = -self.max_torque
        self.tau_applied = tau
        return tau
