"""Desktop test of ctrlPhaseTorque with fake pyb/micropython. Usage: python3 test.py FIRMWARE_DIR UPLOAD_DIR"""
import sys, types, struct, time, os
fw, up = sys.argv[1], sys.argv[2]
NOW = [0]
time.ticks_ms = lambda: NOW[0]
time.ticks_diff = lambda a, b: a - b
pyb = types.ModuleType("pyb")
class Timer:
    def __init__(self, *a, **k): self.cb = k.get("callback")
pyb.Timer = Timer; pyb.delay = lambda ms: None
class CAN: RANGE, MASK, MASK16, MASK32, NORMAL = 1, 2, 3, 4, 5
pyb.CAN = CAN
mp = types.ModuleType("micropython"); mp.const = lambda x: x
SCHED = []; mp.schedule = lambda f, a: SCHED.append((f, a))
sys.modules.update(pyb=pyb, micropython=mp)
for name in ["lib.ll_common", "lib.ll_common.mode_switch", "lib.config", "lib.Robots", "lib.Robots.RobotInterface"]:
    sys.modules[name] = types.ModuleType(name)
sys.modules["lib.config"].DeviceParameters = object
sys.modules["lib.Robots.RobotInterface"].Robot = object
sys.modules["lib.ll_common"].mode_switch = None
sys.path[:0] = [up, fw]
import importlib.util, builtins
builtins.Controller = object  # MicroPython ignores the self-referencing annotation; CPython does not
def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path); m = importlib.util.module_from_spec(spec)
    sys.modules[name] = m; spec.loader.exec_module(m); return m
load("lib.Controllers.ControllerInterface", f"{fw}/lib/Controllers/ControllerInterface.py")
mod = load("lib.Controllers.ctrlPhaseTorque", f"{up}/lib/Controllers/ctrlPhaseTorque.py")

class FakeCan:
    def __init__(self): self.q = []; self.filters = []
    def setfilter(self, *a, **k): self.filters.append(a)
    def any(self, fifo): return bool(self.q)
    def recv(self, fifo, timeout=0): return self.q.pop(0)
class FakeRobot:
    robot_name = "CubeMars_BenchTop02" if "id2" in up else "CubeMars_BenchTop01"
    def __init__(self): self.can = FakeCan(); self.kd = None; self.enabled = False; self.taus = []
    def is_enable(self): return self.enabled
    def enable(self, a): self.enabled = a
    def set_KD_parameter(self, K, B): self.kd = (K, B)
    def set_tau_offset(self, t): self.taus.append(t)
    def calibrate(self, params, index): return True
    def create_report(self, out, index): return index
class Dev: TIMER_CONTROLLER = {"ID": 1, "FREQ": 50}

robot = FakeRobot()
c = mod.ctrlPhaseTorque(robot, f"{up}/config_params/params.json", "ctrlPhaseTorque", Dev())
node = 2 if "id2" in up else 1
assert c.can_id == 0x400 + node, hex(c.can_id)
assert robot.can.filters[0] == (16, CAN.RANGE, 1, (c.can_id, c.can_id))

def frame(tau, on=1, seq=0, cid=None):
    p = bytearray(8); p[0] = seq; p[1] = on; struct.pack_into("<f", p, 4, tau)
    return (cid or c.can_id, False, False, 0, bytes(p))
def near(a, b): return abs(a - b) < 1e-6
def tick():
    c._controller_callback(None)
    while SCHED: f, a = SCHED.pop(0); f(a)
    return robot.taus[-1]

params = [0.0] * 30
# not enabled: frames arrive, torque stays 0
robot.can.q.append(frame(1.0)); assert near(tick(), 0.0)
params[0] = 1; c.set_params_ctrl(params, 0)          # enable
assert robot.kd == (0.0, 0.0) and c.run and robot.enabled
robot.can.q.append(frame(1.5, seq=1)); tick();  assert near(tick(), 1.5)
robot.can.q.append(frame(-5.0, seq=2)); tick(); assert near(tick(), -2.0)       # capped
robot.can.q.append(frame(1.0, on=0)); tick();   assert near(tick(), 0.0)        # flag off
robot.can.q.append(frame(1.0, cid=0x500)); robot.can.q.append(frame(0.7)); tick(); assert near(tick(), 0.7)  # other id ignored
robot.can.q.append(frame(float("nan"))); tick(); assert near(tick(), 0.7)       # NaN ignored
NOW[0] += 101; assert near(tick(), 0.0)                                          # timeout
robot.can.q.append(frame(0.4)); tick(); assert near(tick(), 0.4)                # recovers
params[0] = 1; params[1] = 0.3; c.set_params_ctrl(params, 0); assert near(tick(), 0.3)   # new cap from ROS
params[0] = 0; c.set_params_ctrl(params, 0); assert near(tick(), 0.0) and not c.run       # disable
out = [0.0] * 40; c.create_report(out, 0)
print("node", node, "all checks passed; report", out[:8])
