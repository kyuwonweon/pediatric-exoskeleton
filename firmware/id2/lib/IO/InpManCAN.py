import struct
import time

import pyb  # type: ignore

from lib.CtrlFactory.CtrlFactory import CtrlFactory
from lib.IO.InputManagerInterface import InputManagerInterface


class InpManCAN(InputManagerInterface):
    """
    Receive indexed ROS command samples from CAN and route complete samples to
    CtrlFactory.

    Frame payload (8 bytes):
        byte 0: command sequence number
        byte 1: command-vector index
        byte 2: command-vector signal count
        byte 3: reserved
        byte 4..7: little-endian float32 value

    CAN ID mapping:
        rx_base_id = can_cmd_base_id + can_node_id * can_id_stride
        can_id     = rx_base_id + command_index

    Application ACK (8 bytes):
        byte 0: command sequence number
        byte 1: status (1 = applied, 2 = rejected)
        byte 2: received command count
        byte 3: requested controller header
        byte 4..7: little-endian FNV-1a checksum of received float32 payload bytes

    The ACK defaults to the last CAN ID in the board's command-ID slot:
        ack_id = rx_base_id + can_id_stride - 1
    """

    DEFAULT_CMD_BASE_ID = 0x300
    DEFAULT_NODE_ID = 0
    DEFAULT_ID_STRIDE = 32
    DEFAULT_FIFO = 0
    DEFAULT_FILTER_BANK = 12
    DEFAULT_CAN_BUS = 1
    DEFAULT_BAUDRATE = 1_000_000
    DEFAULT_SAMPLE_POINT = 50
    DEFAULT_MAX_FRAMES_PER_CALLBACK = 64
    DEFAULT_DEBUG_ENABLED = True
    DEFAULT_DEBUG_PERIOD_MS = 1000
    DEFAULT_ACK_ENABLED = False
    DEFAULT_ACK_TX_TIMEOUT_MS = 1

    ACK_STATUS_APPLIED = 1
    ACK_STATUS_REJECTED = 2

    def __init__(self, ctrlFact: CtrlFactory, params_file: str, can=None):
        super().__init__(ctrlFact)

        with open(params_file, "r") as params_handle:
            import json
            self.params = json.load(params_handle)

        input_cfg = self.params.get("input_manager", {})
        robot_cfg = self._get_active_robot_cfg()

        self.can_cmd_base_id = int(
            input_cfg.get("can_cmd_base_id", self.DEFAULT_CMD_BASE_ID)
        )
        self.can_node_id = int(
            robot_cfg.get(
                "can_node_id",
                input_cfg.get("can_node_id", self.DEFAULT_NODE_ID)
            )
        )
        self.can_id_stride = int(
            robot_cfg.get(
                "can_id_stride",
                input_cfg.get("can_id_stride", self.DEFAULT_ID_STRIDE)
            )
        )
        self.fifo_id = int(input_cfg.get("can_fifo", self.DEFAULT_FIFO))
        self.filter_bank = int(
            input_cfg.get("can_filter_bank", self.DEFAULT_FILTER_BANK)
        )
        self.extframe = bool(input_cfg.get("can_extframe", False))
        self.can_bus = int(input_cfg.get("can_bus", self.DEFAULT_CAN_BUS))
        self.can_baudrate = int(
            input_cfg.get("can_baudrate", self.DEFAULT_BAUDRATE)
        )
        self.can_brs_baudrate = int(
            input_cfg.get("can_brs_baudrate", self.can_baudrate)
        )
        self.can_sample_point = int(
            input_cfg.get("can_sample_point", self.DEFAULT_SAMPLE_POINT)
        )
        self.max_frames_per_callback = int(
            input_cfg.get(
                "can_max_frames_per_callback",
                self.DEFAULT_MAX_FRAMES_PER_CALLBACK
            )
        )
        self.debug_enabled = bool(
            input_cfg.get("can_debug_enabled", self.DEFAULT_DEBUG_ENABLED)
        )
        self.debug_period_ms = int(
            input_cfg.get("can_debug_period_ms", self.DEFAULT_DEBUG_PERIOD_MS)
        )
        self.ack_enabled = bool(
            input_cfg.get("can_ack_enabled", self.DEFAULT_ACK_ENABLED)
        )
        self.ack_id_offset = int(
            input_cfg.get("can_ack_id_offset", self.can_id_stride - 1)
        )
        self.ack_tx_timeout_ms = int(
            input_cfg.get(
                "can_ack_tx_timeout_ms",
                self.DEFAULT_ACK_TX_TIMEOUT_MS
            )
        )

        if self.can_node_id < 0:
            raise ValueError("input_manager CAN node id must be >= 0")
        if self.can_id_stride < self.dim_msg:
            raise ValueError(
                "input_manager CAN ID stride ({}) must be >= command count ({})".format(
                    self.can_id_stride,
                    self.dim_msg
                )
            )
        if self.ack_enabled and (
            self.ack_id_offset < self.dim_msg
            or self.ack_id_offset >= self.can_id_stride
        ):
            raise ValueError(
                "input_manager ACK offset ({}) must be >= command count ({}) "
                "and < CAN ID stride ({})".format(
                    self.ack_id_offset,
                    self.dim_msg,
                    self.can_id_stride
                )
            )
        if self.ack_tx_timeout_ms < 0:
            self.ack_tx_timeout_ms = 0
        if self.max_frames_per_callback < 1:
            self.max_frames_per_callback = 1
        if self.debug_period_ms < 100:
            self.debug_period_ms = 100

        self.rx_base_can_id = (
            self.can_cmd_base_id + self.can_node_id * self.can_id_stride
        )
        self.rx_last_can_id = self.rx_base_can_id + self.dim_msg - 1
        self.ack_can_id = self.rx_base_can_id + self.ack_id_offset
        highest_can_id = self.ack_can_id if self.ack_enabled else self.rx_last_can_id
        if not self.extframe and highest_can_id > 0x7FF:
            raise ValueError("Input command CAN ID range exceeds 11-bit IDs")

        self.command_values = [0.0] * self.dim_msg
        self.command_value_bytes = bytearray(self.dim_msg * 4)
        self.received_indices = bytearray(self.dim_msg)
        self.ack_frame = bytearray(8)
        self.active_seq = None
        self.received_count = 0
        self.sample_processed = False

        self.frames_received = 0
        self.frames_rejected = 0
        self.complete_samples = 0
        self.incomplete_samples = 0
        self.process_failures = 0
        self.acks_sent = 0
        self.ack_send_failures = 0
        self.last_completed_seq = None
        self.last_ack_seq = None
        self.last_ack_status = None
        self.last_ack_checksum = None
        self._debug_last_print_ms = time.ticks_ms()
        self._debug_last_frames_received = 0
        self._debug_last_frames_rejected = 0

        self.can = can if can is not None else self._discover_can_instance()
        if self.can is None:
            try:
                self.can = self._create_default_can()
            except Exception as exc:
                print("InpManCAN init failed:", exc)
                self.can = None

        self.connection_failed = self.can is None
        self.receiver_ref = self.receiver
        if self.connection_failed:
            print("InpManCAN unavailable: CAN interface not ready.")
            return

        self._setup_filter()
        self.initialize_timer()
        print(
            "InpManCAN IDs: base=0x{:03X}, node_id={}, stride={}, "
            "rx_base=0x{:03X}, range=0x{:03X}..0x{:03X}, "
            "ack={} ack_id=0x{:03X}, fifo={}, bank={}".format(
                self.can_cmd_base_id,
                self.can_node_id,
                self.can_id_stride,
                self.rx_base_can_id,
                self.rx_base_can_id,
                self.rx_last_can_id,
                self.ack_enabled,
                self.ack_can_id,
                self.fifo_id,
                self.filter_bank
            )
        )

    def _get_active_robot_cfg(self):
        robot_name = getattr(self.ctrlFact.robot, "robot_name", "")
        return self.params.get(robot_name, {})

    def _discover_can_instance(self):
        robot = self.ctrlFact.robot
        for attr_name in ("loadCell", "FSR"):
            sensor = getattr(robot, attr_name, None)
            can_obj = getattr(sensor, "can", None) if sensor is not None else None
            if can_obj is not None:
                return can_obj
        return getattr(robot, "can", None)

    def _create_default_can(self):
        can = pyb.CAN(self.can_bus)
        try:
            can.init(
                pyb.CAN.NORMAL,
                sample_point=self.can_sample_point,
                baudrate=self.can_baudrate,
                brs_baudrate=self.can_brs_baudrate,
                auto_restart=True
            )
            return can
        except TypeError:
            pclk1 = pyb.freq()[2]
            tq_total = 1 + 5 + 3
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
            return can

    def _setup_filter(self):
        try:
            self.can.setfilter(
                self.filter_bank,
                pyb.CAN.RANGE,
                self.fifo_id,
                (self.rx_base_can_id, self.rx_last_can_id),
                extframe=self.extframe
            )
            return
        except Exception:
            pass

        # The command window occupies one power-of-two stride, so this mask
        # accepts the board's slot while software rejects unused IDs.
        if (self.can_id_stride & (self.can_id_stride - 1)) == 0:
            can_mask = 0x7FF & ~(self.can_id_stride - 1)
            try:
                self.can.setfilter(
                    self.filter_bank,
                    pyb.CAN.MASK,
                    self.fifo_id,
                    (self.rx_base_can_id, can_mask)
                )
                return
            except Exception:
                pass

        try:
            self.can.setfilter(
                self.filter_bank,
                pyb.CAN.MASK32,
                self.fifo_id,
                (0x000, 0x000)
            )
            return
        except Exception:
            pass

        self.can.setfilter(
            self.filter_bank,
            pyb.CAN.MASK16,
            self.fifo_id,
            (0x000, 0x000, 0x000, 0x000)
        )

    @staticmethod
    def _extract_can_message(msg):
        if not msg:
            return None
        if len(msg) == 5:
            return msg[0], msg[1], msg[4]
        if len(msg) == 4:
            return msg[0], False, msg[3]
        return None

    @staticmethod
    def _decode_value(payload):
        return struct.unpack("<f", bytes(payload[4:8]))[0]

    def _start_sequence(self, seq):
        if self.active_seq is not None and not self.sample_processed:
            if self.received_count > 0:
                self.incomplete_samples += 1

        self.active_seq = seq
        self.received_count = 0
        self.sample_processed = False
        for index in range(self.dim_msg):
            self.received_indices[index] = 0

    def _handle_message(self, msg):
        decoded = self._extract_can_message(msg)
        if decoded is None:
            self.frames_rejected += 1
            return

        can_id, is_extframe, payload = decoded
        if bool(is_extframe) != self.extframe:
            self.frames_rejected += 1
            return
        if can_id < self.rx_base_can_id or can_id > self.rx_last_can_id:
            return
        if len(payload) < 8:
            self.frames_rejected += 1
            return

        seq = payload[0]
        signal_index = payload[1]
        signal_count = payload[2]
        id_index = can_id - self.rx_base_can_id

        if signal_count != self.dim_msg or signal_index != id_index:
            self.frames_rejected += 1
            return
        if signal_index >= self.dim_msg:
            self.frames_rejected += 1
            return

        if self.active_seq != seq:
            self._start_sequence(seq)

        self.frames_received += 1
        self.command_values[signal_index] = self._decode_value(payload)
        byte_index = signal_index * 4
        self.command_value_bytes[byte_index:byte_index + 4] = payload[4:8]
        if not self.received_indices[signal_index]:
            self.received_indices[signal_index] = 1
            self.received_count += 1

        if self.received_count == self.dim_msg and not self.sample_processed:
            self.sample_processed = True
            self.process_input(self.command_values)

    def _command_checksum(self):
        """
        Return a deterministic checksum over the received float32 payload bytes.
        """
        checksum = 2166136261
        for byte_value in self.command_value_bytes:
            checksum ^= byte_value
            checksum = (checksum * 16777619) & 0xFFFFFFFF
        return checksum

    def _send_ack(self, status, checksum, requested_ctrl_header):
        if not self.ack_enabled or self.can is None or self.active_seq is None:
            return False

        self.ack_frame[0] = self.active_seq & 0xFF
        self.ack_frame[1] = status & 0xFF
        self.ack_frame[2] = self.received_count & 0xFF
        self.ack_frame[3] = requested_ctrl_header & 0xFF
        struct.pack_into("<I", self.ack_frame, 4, checksum)

        try:
            try:
                self.can.send(
                    self.ack_frame,
                    self.ack_can_id,
                    timeout=self.ack_tx_timeout_ms,
                    fdf=False,
                    brs=False,
                    extframe=self.extframe
                )
            except TypeError:
                self.can.send(
                    self.ack_frame,
                    self.ack_can_id,
                    timeout=self.ack_tx_timeout_ms,
                    extframe=self.extframe
                )
            self.acks_sent += 1
            self.last_ack_seq = self.active_seq
            self.last_ack_status = status
            self.last_ack_checksum = checksum
            return True
        except Exception as exc:
            self.ack_send_failures += 1
            if self.debug_enabled:
                print("InpManCAN ACK send error:", exc)
            return False

    def process_input(self, values):
        checksum = self._command_checksum()
        try:
            requested_ctrl_header = int(values[0])
        except (TypeError, ValueError):
            requested_ctrl_header = 0

        try:
            if self.ctrlFact.processInputs(values):
                self.complete_samples += 1
                self.last_completed_seq = self.active_seq
                if requested_ctrl_header == 0:
                    print("InpManCAN: idle/shutdown command received, controller disabled")
                self._send_ack(
                    self.ACK_STATUS_APPLIED,
                    checksum,
                    requested_ctrl_header
                )
                return True
            self.process_failures += 1
        except Exception as exc:
            self.process_failures += 1
            print("InpManCAN process error:", exc)

        self._send_ack(
            self.ACK_STATUS_REJECTED,
            checksum,
            requested_ctrl_header
        )
        return False

    def _maybe_print_debug(self):
        if not self.debug_enabled:
            return

        now = time.ticks_ms()
        elapsed_ms = time.ticks_diff(now, self._debug_last_print_ms)
        if elapsed_ms < self.debug_period_ms:
            return
        if elapsed_ms <= 0:
            elapsed_ms = self.debug_period_ms

        frames_delta = self.frames_received - self._debug_last_frames_received
        rejected_delta = self.frames_rejected - self._debug_last_frames_rejected
        print(
            "InpManCAN dbg: frames={} (+{} @ {:.1f}Hz) rejected={} (+{}) "
            "complete={} incomplete={} process_fail={} seq={} progress={}/{} "
            "acks={} ack_fail={} last_ack={}:{} checksum={}".format(
                self.frames_received,
                frames_delta,
                frames_delta * 1000.0 / elapsed_ms,
                self.frames_rejected,
                rejected_delta,
                self.complete_samples,
                self.incomplete_samples,
                self.process_failures,
                self.active_seq,
                self.received_count,
                self.dim_msg,
                self.acks_sent,
                self.ack_send_failures,
                self.last_ack_seq,
                self.last_ack_status,
                self.last_ack_checksum
            )
        )
        self._debug_last_print_ms = now
        self._debug_last_frames_received = self.frames_received
        self._debug_last_frames_rejected = self.frames_rejected

    def receiver(self, _):
        if self.running or self.connection_failed:
            return
        self.running = True
        try:
            frames_drained = 0
            while (
                frames_drained < self.max_frames_per_callback
                and self.can.any(self.fifo_id)
            ):
                try:
                    msg = self.can.recv(self.fifo_id, timeout=0)
                except OSError:
                    break
                self._handle_message(msg)
                frames_drained += 1
            self._maybe_print_debug()
        except Exception as exc:
            print("InpManCAN receive error:", exc)
        finally:
            self.running = False


# Short alias matching IMTCP and IMUDP naming.
IMCAN = InpManCAN
