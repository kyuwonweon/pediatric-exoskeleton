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


robot = CMBenchTop(_PARAM_FILE, "CubeMars_BenchTop01",
                   _CONTROLLER_BOARD, _DEVICE_TYPE,
                   device_parameters)

ctrlFact = CtrlFactory(robot, _PARAM_FILE)

reporter = ReporterCAN(ctrlFact, _PARAM_FILE)
robot.can = reporter.can  # share CAN with controllers that need it (e.g. ctrlTeleopCAN)

inputMan = InpManCAN(ctrlFact, _PARAM_FILE, can=reporter.can)
reporter.enable_reporter()

## To test reporter:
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

robot.enable(True)









