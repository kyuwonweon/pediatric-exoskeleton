import struct
import time

import micropython                                  # type: ignore
from micropython import const                       # type: ignore
import pyb                                          # type: ignore

from lib.config import DeviceParameters
from lib.Robots.RobotInterface import Robot
from lib.Controllers.ControllerInterface import Controller


class ctrl_Teleop_CAN(Controller):
    """
    Teleoperation controller that replicates the joint position of a remote robot
    received from its ReporterCAN stream.

    The remote robot's ReporterCAN sends one CAN frame per signal at:
        can_id = base_can_id + remote_node_id * id_stride + signal_index

    Signal layout (matches ReporterCAN._build_signal_map):
        0            : time
        1            : ctrl_header  (dim_ctrl_fact_msg = 1)
        2 .. 2+C-1   : ctrl fields  (dim_ctrl_msg = C)
        2+C .. 2+C+D-1 : decorator  (dim_decorator_msg = D)
        2+C+D        : robot_00 = joint position  <-- we listen here

    Config keys (inside the ctrl section of params.json):
        remote_can_node_id     : node_id of the second robot (required)
        remote_can_fifo        : CAN FIFO to use for RX  (default 1)
        remote_can_filter_bank : filter bank index        (default 14)
        rx_timeout_ms          : stale-data timeout       (default 500)

    NOTE: _poll_can and _print_status are never called directly from the timer
    ISR. They are deferred via micropython.schedule so that heap-allocating
    operations (can.recv, struct.unpack, print) run outside interrupt context.
    """

    def __init__(self, robot: Robot, file_name, ctrl_name: str,
                 device_params: DeviceParameters, decorator=False) -> None:
        super().__init__(robot, file_name, ctrl_name, device_params=device_params, decorator=decorator)

        self.K = self.params[ctrl_name]['K']
        self.B = self.params[ctrl_name]['B']
        self.startup_flag = True

        self.eq_angle = float(self.params[ctrl_name]["eq_angle"])
        self.eq_velocity = 0.0
        self.DT_teleop = self.dt

        # Compute the signal index of robot_00 (position) in the remote reporter stream.
        rep = self.params["reporter"]
        self._position_signal_index = (
            1                           # slot 0 is time
            + rep["dim_ctrl_fact_msg"]  # ctrl_header
            + rep["dim_ctrl_msg"]       # per-controller fields
            + rep["dim_decorator_msg"]  # decorator fields
        )  # = robot_00

        remote_node_id = int(self.params[ctrl_name]["remote_can_node_id"])
        base_id        = int(rep.get("can_base_id",   0x500))
        stride         = int(rep.get("can_id_stride", 32))
        self._remote_pos_can_id = base_id + remote_node_id * stride + self._position_signal_index

        self._fifo          = int(self.params[ctrl_name].get("remote_can_fifo",        1))
        self._filter_bank   = int(self.params[ctrl_name].get("remote_can_filter_bank", 14))
        self._rx_timeout_ms = int(self.params[ctrl_name].get("rx_timeout_ms",          500))
        self._last_rx_ms    = time.ticks_ms()
        self._print_tick    = 0

        # Pre-bound references so micropython.schedule() never allocates in the ISR.
        self._poll_scheduled    = False
        self._print_scheduled   = False
        self._poll_can_ref      = self._poll_can
        self._print_status_ref  = self._print_status

        self.can = self._setup_can()
        self.connection_failed = self.can is None

        print(
            "ctrl_Teleop_CAN: remote_node_id={}, pos_signal_idx={}, "
            "remote_pos_can_id=0x{:03X}, fifo={}, bank={}".format(
                remote_node_id, self._position_signal_index,
                self._remote_pos_can_id, self._fifo, self._filter_bank
            )
        )

    # ------------------------------------------------------------------
    # CAN setup
    # ------------------------------------------------------------------

    def _setup_can(self):
        robot = self.robot
        for attr_name in ("loadCell", "FSR"):
            sensor = getattr(robot, attr_name, None)
            can_obj = getattr(sensor, "can", None) if sensor is not None else None
            if can_obj is not None:
                self._setup_filter(can_obj)
                return can_obj
        can_obj = getattr(robot, "can", None)
        if can_obj is not None:
            self._setup_filter(can_obj)
            return can_obj

        rep = self.params.get("reporter", {})
        baudrate     = int(rep.get("can_baudrate",     1_000_000))
        sample_point = int(rep.get("can_sample_point", 50))
        try:
            can = pyb.CAN(1)
            try:
                can.init(pyb.CAN.NORMAL, baudrate=baudrate,
                         sample_point=sample_point, auto_restart=True)
            except TypeError:
                pclk1 = pyb.freq()[2]
                tq_total = 1 + 5 + 3
                prescaler = max(1, pclk1 // (baudrate * tq_total))
                can.init(pyb.CAN.NORMAL, prescaler=prescaler,
                         sjw=1, bs1=5, bs2=3, auto_restart=True)
            self._setup_filter(can)
            return can
        except Exception as e:
            print("ctrl_Teleop_CAN CAN init failed:", e)
            return None

    def _setup_filter(self, can):
        try:
            can.setfilter(
                self._filter_bank, pyb.CAN.RANGE, self._fifo,
                (self._remote_pos_can_id, self._remote_pos_can_id)
            )
            return
        except Exception:
            pass
        try:
            can.setfilter(
                self._filter_bank, pyb.CAN.MASK, self._fifo,
                (self._remote_pos_can_id, 0x7FF)
            )
        except Exception as e:
            print("ctrl_Teleop_CAN filter setup failed:", e)

    # ------------------------------------------------------------------
    # Enable / disable
    # ------------------------------------------------------------------

    def en(self, active=True):
        super().en(active)
        pyb.delay(1000)
        self.robot.set_KD_parameter(self.K, self.B)
        pyb.delay(1000)
        self.run = True

    def set_KD_parameter(self, K: float, B: float) -> None:
        if not (self.K == K) or not (self.B == B):
            self.K = K
            self.B = B
            self.robot.set_KD_parameter(K, B)

    # ------------------------------------------------------------------
    # CAN receive — runs via micropython.schedule, NOT inside the ISR
    # ------------------------------------------------------------------

    def _poll_can(self, _=None):
        self._poll_scheduled = False
        if self.can is None or self.connection_failed:
            return
        try:
            while self.can.any(self._fifo):
                msg = self.can.recv(self._fifo, timeout=0)
                if self._handle_frame(msg):
                    break
        except Exception as e:
            print("ctrl_Teleop_CAN rx error:", e)

    def _handle_frame(self, msg) -> bool:
        if not msg:
            return False
        if len(msg) == 5:
            can_id, _, _, _, payload = msg
        elif len(msg) == 4:
            can_id, _, _, payload = msg
        else:
            return False

        if can_id != self._remote_pos_can_id or len(payload) < 8:
            return False

        # ReporterCAN frame: [seq, signal_idx, count, 0, float32_val (LE)]
        pos = struct.unpack("<f", bytes(payload[4:8]))[0]
        if 0.0 <= pos <= 90.0:
            self.eq_angle = pos
            self._last_rx_ms = time.ticks_ms()
        return True

    def _is_rx_stale(self) -> bool:
        return time.ticks_diff(time.ticks_ms(), self._last_rx_ms) > self._rx_timeout_ms

    # ------------------------------------------------------------------
    # Status print — runs via micropython.schedule, NOT inside the ISR
    # ------------------------------------------------------------------

    def _print_status(self, _=None):
        self._print_scheduled = False
        print("ctrlTeleopCAN: remote_pos={:.2f} deg  local_pos={:.2f} deg  stale={}".format(
            self.eq_angle, self.robot.get_position(), self._is_rx_stale()))

    # ------------------------------------------------------------------
    # CtrlFactory interface
    # ------------------------------------------------------------------

    def set_params_ctrl(self, params: list[float], index: int) -> bool:
        if bool(params[index + 0]) and not self.run and self.startup_flag:
            self.en()
        elif bool(params[index + 0]) and not self.run and not self.startup_flag:
            self.run = True
        elif not bool(params[index + 0]) and self.run:
            self.disable()

        self.set_KD_parameter(params[index + 1], params[index + 2])

        index += self.dim_ctrl_input_msg
        if not self.robot.calibrate(params, index):
            return False
        return True

    def get_params_ctrl(self):
        return [
            self.run,
            self.K,
            self.B,
            self.DT_teleop,
        ]

    def create_report(self, out, index) -> int:
        out[index + 0] = self.eq_angle
        out[index + 1] = self.eq_velocity
        out[index + 2] = self.K
        out[index + 3] = self.B
        index += self.rep_ctrl_msg_dim
        index += self.rep_dec_msg_dim
        return self.robot.create_report(out, index)

    # ------------------------------------------------------------------
    # Controller loop hooks — called from the timer ISR, NO heap allocs
    # ------------------------------------------------------------------

    def _compute_auxiliary(self) -> float:
        if len(self.decorators) > 0:
            self.decorators[0].compute_auxiliary()
        # Defer CAN polling outside the ISR via schedule.
        if not self._poll_scheduled:
            self._poll_scheduled = True
            try:
                micropython.schedule(self._poll_can_ref, 0)
            except RuntimeError:
                self._poll_scheduled = False
        # Throttled status print — only when not running (validation / idle).
        self._print_tick += 1
        if not self.run and self._print_tick >= 100:
            self._print_tick = 0
            if not self._print_scheduled:
                self._print_scheduled = True
                try:
                    micropython.schedule(self._print_status_ref, 0)
                except RuntimeError:
                    self._print_scheduled = False
        return 0.0

    def _compute_des_torque(self) -> float:
        if len(self.decorators) > 0:
            return self.decorators[0].compute_des_torque()
        return self.tau_default

    def _execute_des_pose(self) -> None:
        if len(self.decorators) > 0:
            self.decorators[0].execute_des_pose()

        if self.startup_flag:
            self.robot.set_transition_point(self.robot.get_position(), 0, self.dt)
            self.startup_flag = False
            return

        if not self._is_rx_stale():
            self.robot.set_transition_point(self.eq_angle, self.eq_velocity, self.DT_teleop)
