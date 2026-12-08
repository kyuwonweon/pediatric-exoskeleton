import struct
import time

import pyb  # type: ignore


class TestCANStreamer:
    """
    Listener for ReporterCAN frames.

    Expected frame layout (8 bytes):
      byte 0: sample sequence number
      byte 1: signal index
      byte 2: signal count in each sample
      byte 3: reserved
      byte 4..7: little-endian float32 signal value
    """

    DEFAULT_BASE_ID = 0x500
    DEFAULT_FIFO = 0
    DEFAULT_PRINT_PERIOD_S = 3
    DEFAULT_POLL_DELAY_MS = 10
    DEFAULT_MAX_SIGNALS = 64
    DEFAULT_CAN_BUS = 1
    DEFAULT_MAX_REPORTERS = 1
    DEFAULT_BAUDRATE = 1_000_000
    DEFAULT_SAMPLE_POINT = 50
    DEFAULT_ACCEPT_ALL_FILTER = True

    def __init__(
        self,
        can=None,
        base_can_id=DEFAULT_BASE_ID,
        fifo_id=DEFAULT_FIFO,
        print_period_s=DEFAULT_PRINT_PERIOD_S,
        poll_delay_ms=DEFAULT_POLL_DELAY_MS,
        max_signals=DEFAULT_MAX_SIGNALS,
        extframe=False,
        can_id_stride=None,
        max_reporters=DEFAULT_MAX_REPORTERS,
        can_baudrate=DEFAULT_BAUDRATE,
        can_brs_baudrate=None,
        can_sample_point=DEFAULT_SAMPLE_POINT,
        accept_all_filter=DEFAULT_ACCEPT_ALL_FILTER
    ):
        self.base_can_id = int(base_can_id)
        self.fifo_id = int(fifo_id)
        self.print_period_ms = int(print_period_s * 1000)
        self.poll_delay_ms = int(poll_delay_ms)
        self.max_signals = int(max_signals)
        self.extframe = bool(extframe)
        self.can_id_stride = int(can_id_stride) if can_id_stride is not None else self.max_signals
        self.max_reporters = int(max_reporters)
        self.can_baudrate = int(can_baudrate)
        if can_brs_baudrate is None:
            self.can_brs_baudrate = self.can_baudrate
        else:
            self.can_brs_baudrate = int(can_brs_baudrate)
        self.can_sample_point = int(can_sample_point)
        self.accept_all_filter = bool(accept_all_filter)

        if self.max_reporters < 1:
            raise ValueError("max_reporters must be >= 1")
        if self.can_id_stride < self.max_signals:
            raise ValueError(
                "can_id_stride ({}) must be >= max_signals ({})".format(
                    self.can_id_stride,
                    self.max_signals
                )
            )
        self.max_id_span = self.can_id_stride * self.max_reporters

        self.can = can if can is not None else self._create_default_can()
        self._setup_filter()

        # Latest decoded values by index.
        self.values = [0.0] * self.max_signals
        self.has_value = [False] * self.max_signals

        # Sequence / quality stats.
        self.last_seq = None
        self.frames_received = 0
        self.frames_dropped = 0
        self.seq_jumps = 0
        self.expected_signal_count = 0

        # Multi-reporter storage (node_id extracted from CAN ID):
        # node_id = (can_id - base_can_id) // can_id_stride
        self.primary_node_id = None
        self.values_by_node = {}
        self.has_value_by_node = {}
        self.node_stats = {}

        self._running = False

    @classmethod
    def _create_can(
        cls,
        can_bus=DEFAULT_CAN_BUS,
        loopback=False,
        can_baudrate=DEFAULT_BAUDRATE,
        can_brs_baudrate=None,
        can_sample_point=DEFAULT_SAMPLE_POINT
    ):
        """
        Build a CAN peripheral with cross-board-compatible settings.
        loopback=True is for same-board testing (TX->RX on one board).
        """
        can = pyb.CAN(can_bus)
        mode = pyb.CAN.LOOPBACK if loopback else pyb.CAN.NORMAL
        brs_baud = can_baudrate if can_brs_baudrate is None else int(can_brs_baudrate)

        try:
            # H7/FDCAN style init.
            can.init(
                mode,
                sample_point=can_sample_point,
                baudrate=can_baudrate,
                brs_baudrate=brs_baud,
                auto_restart=True
            )
            return can
        except TypeError:
            # F7/classic CAN style init.
            pclk1 = pyb.freq()[2]
            tq_total = 1 + 5 + 3  # sync + bs1 + bs2
            prescaler = pclk1 // (can_baudrate * tq_total)
            if prescaler < 1:
                prescaler = 1
            can.init(
                mode,
                prescaler=prescaler,
                sjw=1,
                bs1=5,
                bs2=3,
                auto_restart=True
            )
            return can

    def _create_default_can(self):
        return self._create_can(
            loopback=False,
            can_baudrate=self.can_baudrate,
            can_brs_baudrate=self.can_brs_baudrate,
            can_sample_point=self.can_sample_point
        )

    @classmethod
    def create_for_same_board(
        cls,
        ctrlFact,
        params_file,
        print_period_s=DEFAULT_PRINT_PERIOD_S,
        poll_delay_ms=DEFAULT_POLL_DELAY_MS,
        base_can_id=None,
        max_signals=None,
        fifo_id=DEFAULT_FIFO,
        extframe=None,
        can_bus=DEFAULT_CAN_BUS,
        auto_start_reporter=True,
        can_baudrate=DEFAULT_BAUDRATE,
        can_brs_baudrate=None,
        can_sample_point=DEFAULT_SAMPLE_POINT
    ):
        """
        Create a local single-board test setup:
        - one shared CAN peripheral in LOOPBACK mode
        - ReporterCAN transmits
        - TestCANStreamer receives on the same board
        """
        from lib.IO.ReporterCAN import ReporterCAN

        can = cls._create_can(
            can_bus=can_bus,
            loopback=True,
            can_baudrate=can_baudrate,
            can_brs_baudrate=can_brs_baudrate,
            can_sample_point=can_sample_point
        )
        reporter = ReporterCAN(ctrlFact, params_file, can=can)

        resolved_base_id = reporter.tx_base_can_id if base_can_id is None else int(base_can_id)
        resolved_max_signals = reporter.signal_count if max_signals is None else int(max_signals)
        resolved_extframe = reporter.extframe if extframe is None else bool(extframe)

        streamer = cls(
            can=can,
            base_can_id=resolved_base_id,
            fifo_id=fifo_id,
            print_period_s=print_period_s,
            poll_delay_ms=poll_delay_ms,
            max_signals=resolved_max_signals,
            extframe=resolved_extframe,
            can_baudrate=can_baudrate,
            can_brs_baudrate=can_brs_baudrate,
            can_sample_point=can_sample_point
        )

        if auto_start_reporter:
            reporter.enable_reporter()

        return streamer, reporter

    @classmethod
    def create_for_different_boards(
        cls,
        base_can_id=DEFAULT_BASE_ID,
        print_period_s=DEFAULT_PRINT_PERIOD_S,
        max_signals=DEFAULT_MAX_SIGNALS,
        fifo_id=DEFAULT_FIFO,
        poll_delay_ms=DEFAULT_POLL_DELAY_MS,
        extframe=False,
        can_bus=DEFAULT_CAN_BUS,
        can_id_stride=None,
        max_reporters=DEFAULT_MAX_REPORTERS,
        can_baudrate=DEFAULT_BAUDRATE,
        can_brs_baudrate=None,
        can_sample_point=DEFAULT_SAMPLE_POINT
    ):
        """
        Create a listener for a real CAN bus with two (or more) boards.
        The sender must run ReporterCAN on another board with matching settings.
        """
        can = cls._create_can(
            can_bus=can_bus,
            loopback=False,
            can_baudrate=can_baudrate,
            can_brs_baudrate=can_brs_baudrate,
            can_sample_point=can_sample_point
        )
        return cls(
            can=can,
            base_can_id=base_can_id,
            fifo_id=fifo_id,
            print_period_s=print_period_s,
            poll_delay_ms=poll_delay_ms,
            max_signals=max_signals,
            extframe=extframe,
            can_id_stride=can_id_stride,
            max_reporters=max_reporters,
            can_baudrate=can_baudrate,
            can_brs_baudrate=can_brs_baudrate,
            can_sample_point=can_sample_point
        )

    def _setup_filter(self):
        """
        Configure a permissive filter and rely on software ID checks.
        This keeps compatibility across F7/H7 filter APIs.
        """
        if self.accept_all_filter:
            try:
                # H7/FDCAN mask: accept everything on standard IDs.
                self.can.setfilter(0, pyb.CAN.MASK, self.fifo_id, (0x000, 0x000))
                return
            except Exception:
                pass

            try:
                # F7/classic CAN mask fallback: accept everything.
                self.can.setfilter(0, pyb.CAN.MASK32, self.fifo_id, (0x000, 0x000))
                return
            except Exception:
                pass

            try:
                # Last resort for some classic builds.
                self.can.setfilter(0, pyb.CAN.MASK16, self.fifo_id, (0x000, 0x000, 0x000, 0x000))
                return
            except Exception:
                pass

        try:
            # H7/FDCAN: accept the standard-ID range containing ReporterCAN IDs.
            self.can.setfilter(
                0,
                pyb.CAN.RANGE,
                self.fifo_id,
                (self.base_can_id, self.base_can_id + self.max_id_span - 1),
                extframe=self.extframe
            )
            return
        except Exception:
            pass

        try:
            # H7/FDCAN mask fallback: accept everything on standard IDs.
            self.can.setfilter(0, pyb.CAN.MASK, self.fifo_id, (0x000, 0x000))
            return
        except Exception:
            pass

        try:
            # F7/classic CAN mask fallback: accept everything.
            self.can.setfilter(0, pyb.CAN.MASK32, self.fifo_id, (0x000, 0x000))
            return
        except Exception:
            pass

        # Last resort for some classic builds.
        self.can.setfilter(0, pyb.CAN.MASK16, self.fifo_id, (0x000, 0x000, 0x000, 0x000))

    def _decode_value(self, payload):
        return struct.unpack("<f", bytes(payload[4:8]))[0]

    def _decode_reporter_frame(self, msg):
        if not msg:
            return None

        if len(msg) == 5:
            can_id = msg[0]
            payload = msg[4]
        elif len(msg) == 4:
            can_id = msg[0]
            payload = msg[3]
        else:
            return None

        if len(payload) < 8:
            return None

        seq = payload[0]
        idx = payload[1]
        count = payload[2]
        value = self._decode_value(payload)
        return can_id, seq, idx, count, value

    def _ensure_node(self, node_id):
        if node_id not in self.values_by_node:
            self.values_by_node[node_id] = [0.0] * self.max_signals
            self.has_value_by_node[node_id] = [False] * self.max_signals
            self.node_stats[node_id] = {
                "last_seq": None,
                "frames_rx": 0,
                "seq_jumps": 0,
                "expected_signal_count": 0,
                "last_seen_ms": time.ticks_ms()
            }
            if self.primary_node_id is None:
                self.primary_node_id = node_id

    def _handle_message(self, msg):
        if not msg:
            return

        if len(msg) == 5:
            # Newer format: (id, is_ext, is_rtr, fmi, data)
            can_id = msg[0]
            payload = msg[4]
        elif len(msg) == 4:
            # Older format: (id, is_rtr, fmi, data)
            can_id = msg[0]
            payload = msg[3]
        else:
            self.frames_dropped += 1
            return

        if len(payload) < 8:
            self.frames_dropped += 1
            return

        # Keep only ReporterCAN IDs in the configured multi-node span.
        if can_id < self.base_can_id or can_id >= (self.base_can_id + self.max_id_span):
            return

        raw_id = can_id - self.base_can_id
        node_id = raw_id // self.can_id_stride
        id_index = raw_id % self.can_id_stride

        seq = payload[0]
        index = payload[1]
        signal_count = payload[2]

        # Integrity check: payload index and CAN-ID slot index should match.
        if index != id_index:
            self.frames_dropped += 1
            return

        if index >= self.max_signals:
            self.frames_dropped += 1
            return

        self._ensure_node(node_id)
        node_stat = self.node_stats[node_id]

        # Track jumps in sample sequence for quick diagnostics.
        if node_stat["last_seq"] is not None and seq != node_stat["last_seq"]:
            expected = (node_stat["last_seq"] + 1) & 0xFF
            if seq != expected:
                self.seq_jumps += 1
                node_stat["seq_jumps"] += 1
        node_stat["last_seq"] = seq

        value = self._decode_value(payload)
        self.values_by_node[node_id][index] = value
        self.has_value_by_node[node_id][index] = True

        # Backward-compatible single-node mirrors.
        if self.primary_node_id == node_id:
            self.values[index] = value
            self.has_value[index] = True
            self.last_seq = seq

        self.frames_received += 1
        node_stat["frames_rx"] += 1
        node_stat["last_seen_ms"] = time.ticks_ms()

        if signal_count > self.expected_signal_count:
            self.expected_signal_count = signal_count
        if signal_count > node_stat["expected_signal_count"]:
            node_stat["expected_signal_count"] = signal_count

    def _drain_fifo(self):
        while self.can.any(self.fifo_id):
            try:
                msg = self.can.recv(self.fifo_id, timeout=0)
                self._handle_message(msg)
            except OSError:
                break

    def _print_snapshot(self):
        if len(self.node_stats) > 1:
            self.print_available_reporters()
            return

        n = self.expected_signal_count if self.expected_signal_count > 0 else self.max_signals
        n = min(n, self.max_signals)

        print("=== ReporterCAN Snapshot ===")
        print(
            "frames_rx={}, drops={}, seq_jumps={}, last_seq={}".format(
                self.frames_received,
                self.frames_dropped,
                self.seq_jumps,
                self.last_seq
            )
        )

        for idx in range(n):
            if self.has_value[idx]:
                print("idx {:02d}: {:.6f}".format(idx, self.values[idx]))
            else:
                print("idx {:02d}: (no data)".format(idx))

    def print_available_reporters(self):
        """
        Print all discovered ReporterCAN streams (grouped by can_node_id).
        """
        self._drain_fifo()
        now = time.ticks_ms()
        print("=== ReporterCAN Nodes ===")
        print(
            "base=0x{:03X}, stride={}, max_reporters={}, total_frames_rx={}".format(
                self.base_can_id,
                self.can_id_stride,
                self.max_reporters,
                self.frames_received
            )
        )

        if not self.node_stats:
            print("(no reporter node discovered yet)")
            return

        for node_id in sorted(self.node_stats.keys()):
            stat = self.node_stats[node_id]
            tx_base = self.base_can_id + node_id * self.can_id_stride
            age_ms = time.ticks_diff(now, stat["last_seen_ms"])
            signal_count = stat["expected_signal_count"]
            print(
                "node_id={} tx_base=0x{:03X} frames_rx={} seq_jumps={} last_seq={} age_ms={} signals={}".format(
                    node_id,
                    tx_base,
                    stat["frames_rx"],
                    stat["seq_jumps"],
                    stat["last_seq"],
                    age_ms,
                    signal_count
                )
            )

    def run(self):
        self._running = True
        last_print = time.ticks_ms()

        print(
            "Listening CAN: base_id=0x{:03X}, stride={}, max_reporters={}, fifo={}, "
            "baudrate={}, sample_point={}, print_every={}s".format(
                self.base_can_id,
                self.can_id_stride,
                self.max_reporters,
                self.fifo_id,
                self.can_baudrate,
                self.can_sample_point,
                int(self.print_period_ms / 1000)
            )
        )

        try:
            while self._running:
                self._drain_fifo()
                now = time.ticks_ms()
                if time.ticks_diff(now, last_print) >= self.print_period_ms:
                    self._print_snapshot()
                    last_print = now

                pyb.delay(self.poll_delay_ms)
        except KeyboardInterrupt:
            print("Stopping TestCANStreamer.")
            self._running = False

    def run_reporter_discovery(self):
        """
        Run a listener loop that periodically prints discovered reporter nodes.
        """
        self._running = True
        last_print = time.ticks_ms()

        print(
            "Discovering ReporterCAN nodes: base_id=0x{:03X}, stride={}, max_reporters={}, fifo={}, "
            "baudrate={}, sample_point={}, print_every={}s".format(
                self.base_can_id,
                self.can_id_stride,
                self.max_reporters,
                self.fifo_id,
                self.can_baudrate,
                self.can_sample_point,
                int(self.print_period_ms / 1000)
            )
        )

        try:
            while self._running:
                self._drain_fifo()
                now = time.ticks_ms()
                if time.ticks_diff(now, last_print) >= self.print_period_ms:
                    self.print_available_reporters()
                    last_print = now

                pyb.delay(self.poll_delay_ms)
        except KeyboardInterrupt:
            print("Stopping TestCANStreamer discovery.")
            self._running = False

    def run_reporter_sniffer(self):
        """
        Print decoded ReporterCAN frames continuously:
        id, sequence, index, signal_count, float value.
        """
        self._running = True
        print(
            "Sniffing ReporterCAN: fifo={}, baudrate={}, sample_point={}".format(
                self.fifo_id,
                self.can_baudrate,
                self.can_sample_point
            )
        )

        try:
            while self._running:
                if self.can.any(self.fifo_id):
                    try:
                        msg = self.can.recv(self.fifo_id, timeout=0)
                    except OSError:
                        pyb.delay(self.poll_delay_ms)
                        continue

                    decoded = self._decode_reporter_frame(msg)
                    if decoded is not None:
                        can_id, seq, idx, count, value = decoded
                        print(
                            "id=0x{:03X} seq={} idx={}/{} val={:.6f}".format(
                                can_id, seq, idx, count, value
                            )
                        )
                else:
                    pyb.delay(self.poll_delay_ms)
        except KeyboardInterrupt:
            print("Stopping TestCANStreamer sniffer.")
            self._running = False

    def stop(self):
        self._running = False


def run_test_can_streamer(
    base_can_id=TestCANStreamer.DEFAULT_BASE_ID,
    print_period_s=TestCANStreamer.DEFAULT_PRINT_PERIOD_S,
    max_signals=TestCANStreamer.DEFAULT_MAX_SIGNALS,
    can_baudrate=TestCANStreamer.DEFAULT_BAUDRATE,
    can_sample_point=TestCANStreamer.DEFAULT_SAMPLE_POINT
):
    streamer = TestCANStreamer.create_for_different_boards(
        base_can_id=base_can_id,
        print_period_s=print_period_s,
        max_signals=max_signals,
        can_baudrate=can_baudrate,
        can_sample_point=can_sample_point
    )
    streamer.run()
    return streamer


def run_test_can_streamer_same_board(
    ctrlFact,
    params_file,
    print_period_s=TestCANStreamer.DEFAULT_PRINT_PERIOD_S,
    max_signals=None,
    can_bus=TestCANStreamer.DEFAULT_CAN_BUS,
    can_baudrate=TestCANStreamer.DEFAULT_BAUDRATE,
    can_sample_point=TestCANStreamer.DEFAULT_SAMPLE_POINT
):
    streamer, reporter = TestCANStreamer.create_for_same_board(
        ctrlFact=ctrlFact,
        params_file=params_file,
        print_period_s=print_period_s,
        max_signals=max_signals,
        can_bus=can_bus,
        can_baudrate=can_baudrate,
        can_sample_point=can_sample_point
    )
    streamer.run()
    return streamer, reporter


def run_test_can_streamer_different_boards(
    base_can_id=TestCANStreamer.DEFAULT_BASE_ID,
    print_period_s=TestCANStreamer.DEFAULT_PRINT_PERIOD_S,
    max_signals=TestCANStreamer.DEFAULT_MAX_SIGNALS,
    can_bus=TestCANStreamer.DEFAULT_CAN_BUS,
    can_id_stride=None,
    max_reporters=TestCANStreamer.DEFAULT_MAX_REPORTERS,
    can_baudrate=TestCANStreamer.DEFAULT_BAUDRATE,
    can_sample_point=TestCANStreamer.DEFAULT_SAMPLE_POINT
):
    streamer = TestCANStreamer.create_for_different_boards(
        base_can_id=base_can_id,
        print_period_s=print_period_s,
        max_signals=max_signals,
        can_bus=can_bus,
        can_id_stride=can_id_stride,
        max_reporters=max_reporters,
        can_baudrate=can_baudrate,
        can_sample_point=can_sample_point
    )
    streamer.run()
    return streamer


def run_test_can_reporter_discovery(
    base_can_id=TestCANStreamer.DEFAULT_BASE_ID,
    can_id_stride=32,
    max_signals=27,
    max_reporters=8,
    print_period_s=TestCANStreamer.DEFAULT_PRINT_PERIOD_S,
    can_bus=TestCANStreamer.DEFAULT_CAN_BUS,
    can_baudrate=TestCANStreamer.DEFAULT_BAUDRATE,
    can_sample_point=TestCANStreamer.DEFAULT_SAMPLE_POINT
):
    streamer = TestCANStreamer.create_for_different_boards(
        base_can_id=base_can_id,
        print_period_s=print_period_s,
        max_signals=max_signals,
        can_bus=can_bus,
        can_id_stride=can_id_stride,
        max_reporters=max_reporters,
        can_baudrate=can_baudrate,
        can_sample_point=can_sample_point
    )
    streamer.run_reporter_discovery()
    return streamer


def run_test_can_reporter_sniffer(
    base_can_id=TestCANStreamer.DEFAULT_BASE_ID,
    can_id_stride=32,
    max_signals=27,
    max_reporters=8,
    can_bus=TestCANStreamer.DEFAULT_CAN_BUS,
    can_baudrate=TestCANStreamer.DEFAULT_BAUDRATE,
    can_sample_point=TestCANStreamer.DEFAULT_SAMPLE_POINT
):
    streamer = TestCANStreamer.create_for_different_boards(
        base_can_id=base_can_id,
        print_period_s=TestCANStreamer.DEFAULT_PRINT_PERIOD_S,
        max_signals=max_signals,
        can_bus=can_bus,
        can_id_stride=can_id_stride,
        max_reporters=max_reporters,
        can_baudrate=can_baudrate,
        can_sample_point=can_sample_point
    )
    streamer.run_reporter_sniffer()
    return streamer
