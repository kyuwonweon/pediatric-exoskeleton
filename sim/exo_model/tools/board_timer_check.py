"""Read-only: did the robot timer stop after an error? Prints robot.run, whether vel still changes, IMU angles, pos."""
import os, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import serial
from usb_logger import enter_raw, leave_raw, find_port
CODE = """
def t(f):
    try:
        return repr(f())
    except Exception as e:
        return 'ERROR ' + repr(e)
print('R,robot.run =', t(lambda: robot.run))
import time
v=[]
for i in range(5):
    v.append(robot.vel)
    time.sleep_ms(100)
print('R,vel x5 over 0.5 s =', v, '-> timer', 'RUNNING' if len(set(v)) > 1 else 'STOPPED (values identical)')
print('R,imu angles =', t(lambda: robot.imu_str.get_angles()))
print('R,pos =', t(lambda: robot.pos))
print('END')
"""
ser = serial.Serial(sys.argv[1] if len(sys.argv) > 1 else find_port(), 115200, timeout=0.1)
enter_raw(ser)
ser.write(CODE.encode()); ser.write(b"\x04")
buf = b""; t = time.time() + 10
while b"END" not in buf and time.time() < t:
    buf += ser.read(ser.in_waiting or 1)
leave_raw(ser); ser.close()
text = buf.decode(errors="replace").replace("OKR,", "\nR,")  # raw REPL glues "OK" to the first line
print("\n".join(l[2:] for l in text.splitlines() if l.startswith("R,")) or text[-800:])
