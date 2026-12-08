# USB-stick logging (portenta_logger): when armed, reserve its two buffers
# first, before the app fragments the heap. Plain bytearrays only (about
# 20 KB): importing the logger this early leaves the app too little memory.
# Experimental, disabled: uncomment together with the UsbSession block below.
# import os
# usb_buffers = None
# if "usb_log.arm" in os.listdir("/flash"):
#     usb_buffers = (bytearray(16 * 1024 + 32), bytearray(4096 + 32))

import time

import micropython                                  # type: ignore
from micropython import const                       # type: ignore
import pyb                                          # type: ignore
import json
from lib import config
from lib.ll_common import mode_switch

from lib.IO.NetworkManager import NetworkManager, AccessPointManager
# from lib.Robots.robotFoxKnee import FoxKnee
from lib.Robots.robotCMBenchTop import CMBenchTop
# from lib.Controllers.ctrlOscillatorPos import ctrlOscillatorPos
# from lib.Controllers.ctrlFBTransp_Swing import ctrl_FB_Transp
# from lib.Controllers.ctrlFFTransp import ctrl_FF_Transp
# from lib.Controllers.ctrlTelop import ctrl_Teleop
# from lib.Controllers.ctrlSMWalking import CtrlSMWalking
from lib.IO.ReporterWifi import ReporterWifi
from lib.IO.ReporterWifiUDP import ReporterWifiUDP
from lib.IO.ReporterCAN import ReporterCAN

from lib.IO.InManTCP import IMTCP
from lib.IO.InManUDP import IMUDP
from lib.IO.InpManCAN import InpManCAN
from lib.CtrlFactory.CtrlFactory import CtrlFactory

# from lib.IO.ReporterStdOut import ReporterStdOut

BOARD_EVEREST_BREAKOUT = 0
BOARD_LL_CONTROL_BOARD_VB_1_1 = 1   # Pyboard SF6
BOARD_PORTENTA_ADAPTER = 2          # Portenta H7 adapter for VB_1_1
BOARD_LL_CONTROL_BOARD_VB_2_0 = 3   # Portenta H7
BOARD_LL_CONTROL_BOARD_VB_3_0 = 4   # Portenta H7 Fox Knee

DEVICE_HYBRID_KNEE = 0
DEVICE_FOX_KNEE = 1
DEVICE_CUBE_MARS_BENCHTOP = 2

_CONTROLLER_BOARD = BOARD_LL_CONTROL_BOARD_VB_2_0
_DEVICE_TYPE = DEVICE_CUBE_MARS_BENCHTOP
_PARAM_FILE = "config_params/params.json"


selector = mode_switch.selector
device_parameters = (
    config.DeviceParameters(selector.device_id)
)


robot = CMBenchTop(_PARAM_FILE, "CubeMars_BenchTop02",
                   _CONTROLLER_BOARD, _DEVICE_TYPE,
                   device_parameters)

ctrlFact = CtrlFactory(robot, _PARAM_FILE)

reporter = ReporterCAN(ctrlFact, _PARAM_FILE)
robot.can = reporter.can  # share CAN with controllers that need it (e.g. ctrlTeleopCAN)

inputMan = InpManCAN(ctrlFact, _PARAM_FILE, can=reporter.can)

reporter.enable_reporter()

# To test reporter:
# same board (loopback, with ReporterCAN auto-started)
# from lib.IO.TestCANStreamer import run_test_can_streamer_same_board
# run_test_can_streamer_same_board(ctrlFact, _PARAM_FILE, print_period_s=3, max_signals=27)
# different boards (receiver board)
# from lib.IO.TestCANStreamer import run_test_can_streamer_different_boards
# run_test_can_streamer_different_boards(base_can_id=0x500, print_period_s=3, max_signals=27)



# netManager = NetworkManager()
# IP = netManager.connect_WLAN()
# print("Personal IP:"+ IP)
#
# reporter_ip = "192.168.0.252"
# # # input manager for receiving control input:
# inputMan = IMTCP(ctrlFact=ctrlFact, receiver_ip=IP)
# # reporter for streaming outside relevant topics
# reporter = ReporterWifiUDP(ctrlFact, _PARAM_FILE, reporter_ip)
# reporter.enable_reporter()

# USB-stick logging (portenta_logger): only when /flash/usb_log.arm exists.
# Setup blocks ~1.5 s, so it runs before the robot is enabled.
# usb_session = None
# if usb_buffers:
#     try:
#         from portenta_logger.app_session import UsbSession
#         usb_session = UsbSession.prepare_if_armed(reporter.create_report, reporter.signal_count,
#                                                   names=reporter.get_signal_map(),
#                                                   buffers=usb_buffers)
#     except Exception as e:
#         print("USB logging setup failed:", e)
#
robot.enable(True)
#
# if usb_session:
#     usb_session.run()  # logs for the armed time, then returns; no reset
#     try:  # diagnostics: did logging starve the CAN command path?
#         usb_session.log.write("APP_CAN", "inputMan frames={} rejected={} complete={} incomplete={} "
#                               "acks={} ack_failures={} | reporter sent={} dropped={}".format(
#                                   inputMan.frames_received, inputMan.frames_rejected,
#                                   inputMan.complete_samples, inputMan.incomplete_samples,
#                                   inputMan.acks_sent, inputMan.ack_send_failures,
#                                   reporter.sent_frames, reporter.dropped_frames))
#         ctrl = ctrlFact.ctrl
#         usb_session.log.write("APP_CTRL", "ctrl={} run={} state={} activity={} pending={} "
#                               "profiles_loaded={}".format(
#                                   type(ctrl).__name__, getattr(ctrl, "run", None),
#                                   getattr(ctrl, "state_number", None),
#                                   getattr(ctrl, "activity", None),
#                                   getattr(ctrl, "pending_activity", None),
#                                   [p is not None for p in getattr(ctrl, "profiles", [])]))
#     except Exception as e:
#         print("APP_CAN diagnostics failed:", e)
#


# import pyb, time
#
# def init_can_any(can_bus=1, baud=500000, sp=50):
#     can = pyb.CAN(can_bus)
#     try:
#         can.init(
#             pyb.CAN.NORMAL,          # use NORMAL so this node can ACK
#             baudrate=baud,
#             brs_baudrate=baud,
#             sample_point=sp,
#             auto_restart=True
#         )
#     except TypeError:
#         pclk1 = pyb.freq()[2]
#         tq_total = 1 + 5 + 3
#         prescaler = max(1, pclk1 // (baud * tq_total))
#         can.init(
#             pyb.CAN.NORMAL,
#             prescaler=prescaler, sjw=1, bs1=5, bs2=3,
#             auto_restart=True
#         )
#
#     # Accept everything on FIFO0 + FIFO1 (fallbacks for different ports)
#     try:
#         can.setfilter(0, pyb.CAN.MASK, 0, (0x000, 0x000))
#     except Exception:
#         try:
#             can.setfilter(0, pyb.CAN.MASK32, 0, (0x000, 0x000))
#         except Exception:
#             can.setfilter(0, pyb.CAN.MASK16, 0, (0x000, 0x000, 0x000, 0x000))
#
#     try:
#         can.setfilter(1, pyb.CAN.MASK, 1, (0x000, 0x000))
#     except Exception:
#         pass
#
#     return can
#
# can = init_can_any(can_bus=1, baud=500000, sp=50)
# print("SNIFFER ready state/info:", can.state(), can.info())
#
# counts = {}
# total = 0
# t0 = time.ticks_ms()
#
# while True:
#     for fifo in (0, 1):
#         while can.any(fifo):
#             msg = can.recv(fifo, timeout=0)
#
#             if len(msg) == 5:
#                 can_id, is_ext, is_rtr, fmi, data = msg
#             else:
#                 can_id, is_rtr, fmi, data = msg
#                 is_ext = False
#
#             payload = bytes(data)
#             total += 1
#             counts[can_id] = counts.get(can_id, 0) + 1
#
#             print("fifo=%d id=0x%X ext=%s rtr=%s len=%d data=%s" %
#                   (fifo, can_id, is_ext, is_rtr, len(payload), payload))
#
#     if time.ticks_diff(time.ticks_ms(), t0) >= 3000:
#         print("---- summary ---- total=%d unique_ids=%d state=%s info=%s" %
#               (total, len(counts), can.state(), can.info()))
#         for k in sorted(counts):
#             print("id 0x%X -> %d" % (k, counts[k]))
#         t0 = time.ticks_ms()
#
#     pyb.delay(5)


