import struct
import time

import pyb  # type: ignore

from lib.CtrlFactory.CtrlFactory import CtrlFactory
from lib.IO.ReporterInterface import Reporter


class ReporterCAN(Reporter):
    """
    One-index-one-meaning CAN reporter.

    Frame format (8 bytes, classic CAN):
        byte 0: sample sequence number
        byte 1: signal index
        byte 2: signal count in each sample
        byte 3: reserved
        byte 4..7: little-endian float32 signal value

    CAN ID mapping:
      tx_base_id = base_id + can_node_id * can_id_stride
      can_id = tx_base_id + signal_index

    This lets multiple boards publish the same signal indices without overlap.
    The index is also included in the payload for easier decoding/diagnostics.
    """

    DEFAULT_BASE_ID = 0x500
    DEFAULT_EXTFRAME = False
    DEFAULT_NODE_ID = 0
    DEFAULT_ID_STRIDE = 32
    DEFAULT_TX_TIMEOUT_MS = 0
    DEFAULT_BAUDRATE = 1_000_000
    DEFAULT_SAMPLE_POINT = 50
    DEFAULT_AUTO_RECOVER = True
    DEFAULT_RECOVER_FAIL_THRESHOLD = 200
    DEFAULT_RECOVER_COOLDOWN_MS = 1500
    DEFAULT_DEBUG_ENABLED = True
    DEFAULT_DEBUG_PERIOD_MS = 1000

    def __init__(
        self,
        ctrlFact: CtrlFactory,
        params_file: str,
        can=None
    ):
        super().__init__(ctrlFact, params_file)

        # Report always contains [time + ctrlFactory/controller/robot fields].
        self.signal_count = self.dim_msg + 1
        self.sample_seq = 0

        reporter_cfg = self.params.get("reporter", {})
        robot_cfg = self._get_active_robot_cfg()

        self.base_can_id = int(reporter_cfg.get("can_base_id", self.DEFAULT_BASE_ID))
        self.extframe = bool(reporter_cfg.get("can_extframe", self.DEFAULT_EXTFRAME))

        # Optional settings for APIs supporting FDCAN arguments.
        self.use_fdf = bool(reporter_cfg.get("can_use_fdf", False))
        self.use_brs = bool(reporter_cfg.get("can_use_brs", False))
        self.tx_timeout_ms = int(reporter_cfg.get("can_tx_timeout_ms", self.DEFAULT_TX_TIMEOUT_MS))
        self.can_baudrate = int(reporter_cfg.get("can_baudrate", self.DEFAULT_BAUDRATE))
        self.can_brs_baudrate = int(reporter_cfg.get("can_brs_baudrate", self.can_baudrate))
        if not self.use_brs:
            # Keep data-phase timing aligned with nominal timing when BRS mode is disabled.
            self.can_brs_baudrate = self.can_baudrate
        self.can_sample_point = int(reporter_cfg.get("can_sample_point", self.DEFAULT_SAMPLE_POINT))
        self.can_auto_recover = bool(reporter_cfg.get("can_auto_recover", self.DEFAULT_AUTO_RECOVER))
        self.can_recover_fail_threshold = int(
            reporter_cfg.get("can_recover_fail_threshold", self.DEFAULT_RECOVER_FAIL_THRESHOLD)
        )
        self.can_recover_cooldown_ms = int(
            reporter_cfg.get("can_recover_cooldown_ms", self.DEFAULT_RECOVER_COOLDOWN_MS)
        )
        self.debug_enabled = bool(reporter_cfg.get("can_debug_enabled", self.DEFAULT_DEBUG_ENABLED))
        self.debug_period_ms = int(reporter_cfg.get("can_debug_period_ms", self.DEFAULT_DEBUG_PERIOD_MS))
        if self.debug_period_ms < 100:
            self.debug_period_ms = 100
        if self.can_recover_fail_threshold < 1:
            self.can_recover_fail_threshold = 1
        if self.can_recover_cooldown_ms < 0:
            self.can_recover_cooldown_ms = 0

        # Board-specific CAN-ID slot:
        # tx_base_id = base_can_id + node_id * id_stride
        self.can_node_id = int(
            robot_cfg.get("can_node_id", reporter_cfg.get("can_node_id", self.DEFAULT_NODE_ID))
        )
        default_stride = self._compute_default_stride(self.signal_count)
        self.can_id_stride = int(
            robot_cfg.get("can_id_stride", reporter_cfg.get("can_id_stride", default_stride))
        )

        if self.can_node_id < 0:
            raise ValueError("can_node_id must be >= 0")
        if self.can_id_stride < self.signal_count:
            raise ValueError(
                "can_id_stride ({}) must be >= signal_count ({})".format(
                    self.can_id_stride,
                    self.signal_count
                )
            )

        self.tx_base_can_id = self.base_can_id + self.can_node_id * self.can_id_stride
        self.frames_per_callback = int(
            reporter_cfg.get("can_frames_per_callback", self.signal_count)
        )
        if self.frames_per_callback < 1:
            self.frames_per_callback = 1
        if self.frames_per_callback > self.signal_count:
            self.frames_per_callback = self.signal_count

        # Reusable payload buffer to avoid per-frame allocation.
        self.tx_frame = bytearray(8)

        self.sent_frames = 0
        self.dropped_frames = 0
        self.consecutive_send_failures = 0
        self.max_consecutive_send_failures = 0
        self.last_recover_attempt_ms = time.ticks_ms()
        self.recover_attempts = 0
        self.recover_success = 0
        self.signal_map = self._build_signal_map()
        self._next_signal_index = 0
        self._debug_last_print_ms = time.ticks_ms()
        self._debug_last_sent_frames = 0
        self._debug_last_dropped_frames = 0
        self._debug_last_can_id_attempted = None
        self._debug_last_can_id_sent = None

        if not self.extframe and (self.tx_base_can_id + self.signal_count - 1 > 0x7FF):
            raise ValueError(
                "CAN ID range exceeds 11-bit standard IDs. "
                "Use a lower base ID or enable extended frames."
            )

        self.can = can if can is not None else self._discover_can_instance()
        if self.can is None:
            # Fallback: initialize a dedicated CAN peripheral.
            try:
                self.can = self._create_default_can()
            except Exception as e:
                print("ReporterCAN init failed:", e)
                self.can = None

        self.connection_failed = self.can is None
        if self.connection_failed:
            print("ReporterCAN unavailable: CAN interface not ready.")
            return

        self.start_timer()
        self.t0 = time.ticks_ms()

        print(
            "ReporterCAN IDs: base=0x{:03X}, node_id={}, stride={}, tx_base=0x{:03X}, "
            "frames/callback={}, tx_timeout_ms={}, baudrate={}, brs_baudrate={}, use_brs={}".format(
                self.base_can_id,
                self.can_node_id,
                self.can_id_stride,
                self.tx_base_can_id,
                self.frames_per_callback,
                self.tx_timeout_ms,
                self.can_baudrate,
                self.can_brs_baudrate,
                self.use_brs
            )
        )

    def _get_active_robot_cfg(self):
        """
        Return params for the currently active robot section, e.g. CubeMars_BenchTop.
        """
        robot = self.ctrlFact.robot
        robot_name = getattr(robot, "robot_name", "")
        return self.params.get(robot_name, {})

    def _compute_default_stride(self, signal_count):
        """
        Default stride is next power-of-two >= signal_count (min DEFAULT_ID_STRIDE).
        """
        stride = 1
        while stride < signal_count:
            stride <<= 1
        if stride < self.DEFAULT_ID_STRIDE:
            stride = self.DEFAULT_ID_STRIDE
        return stride

    def _discover_can_instance(self):
        """
        Reuse an already initialized CAN object from the active robot if one is
        available (preferred to avoid double-initialization of the peripheral).
        """
        robot = self.ctrlFact.robot

        for attr_name in ("loadCell", "FSR"):
            sensor = getattr(robot, attr_name, None)
            can_obj = getattr(sensor, "can", None) if sensor is not None else None
            if can_obj is not None:
                return can_obj

        return getattr(robot, "can", None)

    def _build_signal_map(self):
        """
        Build a deterministic index->meaning table.
        Custom names can be provided in params["reporter"]["can_signal_labels"].
        """
        reporter_cfg = self.params.get("reporter", {})
        custom = reporter_cfg.get("can_signal_labels", [])
        if len(custom) == self.signal_count:
            return tuple(custom)

        names = ["report_time_s", "ctrl_header"]
        names.extend("ctrl_{:02d}".format(i) for i in range(self.rep_ctrl_msg_dim))
        names.extend("decorator_{:02d}".format(i) for i in range(self.rep_dec_msg_dim))
        names.extend("robot_{:02d}".format(i) for i in range(self.rep_robot_msg_dim))

        if len(names) != self.signal_count:
            names = ["signal_{:02d}".format(i) for i in range(self.signal_count)]
        return tuple(names)

    def _create_default_can(self):
        """
        Initialize CAN with common settings for both H7/F7-style APIs.
        """
        can = pyb.CAN(1)
        self._init_can_with_current_config(can)
        return can

    def _init_can_with_current_config(self, can):
        """
        Initialize an existing CAN object using current reporter configuration.
        """
        try:
            # H7/FDCAN style:
            can.init(
                pyb.CAN.NORMAL,
                sample_point=self.can_sample_point,
                baudrate=self.can_baudrate,
                brs_baudrate=self.can_brs_baudrate,
                auto_restart=True
            )
            return
        except TypeError:
            # F7/classic CAN style:
            pclk1 = pyb.freq()[2]
            tq_total = 1 + 5 + 3  # sync + bs1 + bs2
            prescaler = pclk1 // (self.can_baudrate * tq_total)
            if prescaler < 1:
                prescaler = 1
            can.init(
                pyb.CAN.NORMAL,
                prescaler=prescaler,
                sjw=1,
                bs1=5,
                bs2=3,
                auto_restart=True
            )
            return

    def _try_recover_can(self):
        """
        Try to recover CAN after sustained send failures.
        Cooldown is enforced to avoid rapid re-init loops.
        """
        if not self.can_auto_recover or self.can is None:
            return False

        now = time.ticks_ms()
        if time.ticks_diff(now, self.last_recover_attempt_ms) < self.can_recover_cooldown_ms:
            return False

        self.last_recover_attempt_ms = now
        self.recover_attempts += 1

        state, info = self.get_can_diag()
        print(
            "ReporterCAN recover attempt {}: consecutive_failures={}, can_state={}, can_info={}".format(
                self.recover_attempts, self.consecutive_send_failures, state, info
            )
        )

        try:
            self._init_can_with_current_config(self.can)
            self.consecutive_send_failures = 0
            self.recover_success += 1
            print(
                "ReporterCAN recover success: attempts={}, successes={}".format(
                    self.recover_attempts, self.recover_success
                )
            )
            return True
        except Exception as e:
            print("ReporterCAN recover failed:", e)
            return False

    def get_signal_map(self):
        return self.signal_map

    def _pack_frame(self, signal_index: int, signal_value: float):
        self.tx_frame[0] = self.sample_seq
        self.tx_frame[1] = signal_index & 0xFF
        self.tx_frame[2] = self.signal_count & 0xFF
        self.tx_frame[3] = 0
        struct.pack_into("<f", self.tx_frame, 4, signal_value)

    def _send_frame(self, can_id: int) -> bool:
        self._debug_last_can_id_attempted = can_id
        # Preferred call signature on H747 FDCAN builds:
        try:
            self.can.send(
                self.tx_frame,
                can_id,
                timeout=self.tx_timeout_ms,
                fdf=self.use_fdf,
                brs=self.use_brs,
                extframe=self.extframe
            )
            self.sent_frames += 1
            self.consecutive_send_failures = 0
            self._debug_last_can_id_sent = can_id
            return True
        except TypeError:
            # Compatibility path for APIs that don't expose fdf/brs kwargs.
            try:
                self.can.send(
                    self.tx_frame,
                    can_id,
                    timeout=self.tx_timeout_ms,
                    extframe=self.extframe
                )
                self.sent_frames += 1
                self.consecutive_send_failures = 0
                self._debug_last_can_id_sent = can_id
                return True
            except OSError:
                self.consecutive_send_failures += 1
                if self.consecutive_send_failures > self.max_consecutive_send_failures:
                    self.max_consecutive_send_failures = self.consecutive_send_failures
                return False
        except OSError:
            self.consecutive_send_failures += 1
            if self.consecutive_send_failures > self.max_consecutive_send_failures:
                self.max_consecutive_send_failures = self.consecutive_send_failures
            return False

    def _maybe_print_debug(self):
        if not self.debug_enabled:
            return

        now = time.ticks_ms()
        if time.ticks_diff(now, self._debug_last_print_ms) < self.debug_period_ms:
            return

        elapsed_ms = time.ticks_diff(now, self._debug_last_print_ms)
        if elapsed_ms <= 0:
            elapsed_ms = self.debug_period_ms

        sent_delta = self.sent_frames - self._debug_last_sent_frames
        dropped_delta = self.dropped_frames - self._debug_last_dropped_frames
        tx_hz = (sent_delta * 1000.0) / elapsed_ms
        drop_hz = (dropped_delta * 1000.0) / elapsed_ms
        state, info = self.get_can_diag()

        print(
            "ReporterCAN dbg: tx_base=0x{:03X} sent={} (+{} @ {:.1f}Hz) dropped={} (+{} @ {:.1f}Hz) "
            "cons_fail={} max_fail={} last_try={} last_ok={} can_state={} can_info={}".format(
                self.tx_base_can_id,
                self.sent_frames,
                sent_delta,
                tx_hz,
                self.dropped_frames,
                dropped_delta,
                drop_hz,
                self.consecutive_send_failures,
                self.max_consecutive_send_failures,
                "0x{:03X}".format(self._debug_last_can_id_attempted) if self._debug_last_can_id_attempted is not None else "None",
                "0x{:03X}".format(self._debug_last_can_id_sent) if self._debug_last_can_id_sent is not None else "None",
                state,
                info
            )
        )

        self._debug_last_print_ms = now
        self._debug_last_sent_frames = self.sent_frames
        self._debug_last_dropped_frames = self.dropped_frames

    def get_can_diag(self):
        """
        Return a tuple (state, info_list_or_None) for quick debugging.
        """
        state = None
        info = None
        try:
            state = self.can.state()
        except Exception:
            state = None
        try:
            info = self.can.info()
        except Exception:
            info = None
        return state, info

    def reporter(self, _):
        if self.sending or self.connection_failed:
            return
        self.sending = True

        try:
            self.create_report(self.msg_floats, 0)

            for _ in range(self.frames_per_callback):
                signal_index = self._next_signal_index
                self._pack_frame(signal_index, self.msg_floats[signal_index])
                can_id = self.tx_base_can_id + signal_index
                if not self._send_frame(can_id):
                    self.dropped_frames += 1
                self._next_signal_index += 1
                if self._next_signal_index >= self.signal_count:
                    self._next_signal_index = 0
                    self.sample_seq = (self.sample_seq + 1) & 0xFF

            if self.consecutive_send_failures >= self.can_recover_fail_threshold:
                self._try_recover_can()

            # Periodic health print without flooding REPL.
            if self.dropped_frames > 0 and (self.dropped_frames % 1000 == 0):
                state, info = self.get_can_diag()
                print(
                    "ReporterCAN warning: sent={}, dropped={}, consecutive_failures={}, max_consecutive_failures={}, can_state={}, can_info={}".format(
                        self.sent_frames,
                        self.dropped_frames,
                        self.consecutive_send_failures,
                        self.max_consecutive_send_failures,
                        state,
                        info
                    )
                )
            self._maybe_print_debug()

        except Exception as e:
            print("ReporterCAN runtime error:", e)
        finally:
            self.sending = False

    def report_callback(self, timer_object):
        if not self.connection_failed:
            super().report_callback(timer_object)
