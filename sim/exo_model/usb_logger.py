#!/usr/bin/env python3
"""Read-only USB logger for the CubeMars exo Portenta board.

Streams drive-internal signals that the CAN report does not carry (the
position-loop command = PVT reference, commanded torque) to a CSV, while the
board keeps running its normal CAN control from rqt. Nothing on the board is
written: it enters the raw REPL without a soft reset, runs a print loop over
the objects main.py left in globals, and on Ctrl-C stops the loop and returns
to the normal REPL.

Usage:
    python3 usb_logger.py                 # auto-detect port, 50 Hz, until Ctrl-C
    python3 usb_logger.py --tag id2_walk_dt05 --hz 100
    python3 usb_logger.py --check         # print a few samples and exit

Columns:
    host_time   laptop wall clock [s] (same clock as rosbag timestamps)
    board_ms    board time.ticks_ms()
    rep_t       reporter.count / reporter_frq = field 0 of /robot_state_* in the bag
    ctrl_hdr    active controller header, run, state (state_number)
    q_des, qdot_des, dt   parameters of the current state-machine state
    K, B        robot impedance params; Kpp, Kpv, Kpt drive loop gains
    pos, vel, acc         joint angle [deg], vel [deg/s], acc
    theta_des   drive position-loop command converted to joint deg
    tau_des     drive torque-loop command, tau_act drive actual torque (drive units)
    current     quadrature current [A], pos_incr thigh incremental encoder [deg]
"""
import argparse
import csv
import os
import sys
import time

import serial
import serial.tools.list_ports

COLS = ["board_ms", "rep_t", "ctrl_hdr", "run", "state", "q_des", "qdot_des", "dt",
        "K", "B", "Kpp", "Kpv", "Kpt", "pos", "vel", "acc",
        "theta_des", "tau_des", "tau_act", "current", "pos_incr"]

# Runs on the board. Only reads attributes; getattr defaults keep it alive if
# the controller is swapped from rqt mid-run.
BOARD_CODE = """
import time
r=robot; f=ctrlFact; rep=reporter
period=%d
print('H,'+r.__class__.__name__)
nxt=time.ticks_ms()
while True:
    c=f.ctrl
    st=None
    try:
        st=c.states[c.current_state]
    except Exception:
        pass
    try:
        print('D,%%d,%%.4f,%%s,%%d,%%s,%%s,%%s,%%s,%%s,%%s,%%s,%%s,%%s,%%s,%%s,%%s,%%s,%%s,%%s,%%s,%%s' %% (
            time.ticks_ms(), rep.count/rep.reporter_frq, getattr(c,'ctrl_header',''),
            1 if getattr(c,'run',False) else 0, getattr(c,'state_number',''),
            getattr(st,'q_des',''), getattr(st,'qdot_des',''), getattr(st,'dt',''),
            r.K, r.B, r.Kpp, r.Kpv, r.Kpt, r.pos, r.vel, r.acc,
            r.get_theta_des(), r.get_torque_des(), r.get_torque_act(),
            r.get_current(), r.get_position_incr_encoder()))
    except Exception as e:
        print('E,'+repr(e))
    nxt=time.ticks_add(nxt,period)
    w=time.ticks_diff(nxt,time.ticks_ms())
    if w>0:
        time.sleep_ms(w)
    else:
        nxt=time.ticks_ms()
"""


def find_port():
    for p in serial.tools.list_ports.comports():
        if p.vid == 0x2341:  # Arduino (Portenta)
            return p.device
    sys.exit("No Portenta found. Plug in USB and close any other serial monitor.")


def read_until(ser, marker, timeout=3.0):
    buf = b""
    t_end = time.time() + timeout
    while time.time() < t_end:
        buf += ser.read(ser.in_waiting or 1)
        if buf.endswith(marker):
            return buf
    raise RuntimeError("board did not answer (got %r)" % buf[-200:])


def wait_for_prompt(ser, timeout=60.0):
    # Ctrl-C during boot kills main.py before it builds the robot, so only
    # interrupt once main.py is done and the board sits at the ">>> " prompt.
    # A bare Enter is harmless there and makes the board print the prompt again.
    t_end = time.time() + timeout
    told = False
    while time.time() < t_end:
        ser.reset_input_buffer()
        ser.write(b"\r")
        buf = b""
        t_read = time.time() + 0.5
        while time.time() < t_read:
            buf += ser.read(ser.in_waiting or 1)
        if b">>> " in buf or b"\r\n>" in buf:
            return
        if not told:
            print("waiting for the board to finish booting (main.py)...")
            told = True
    sys.exit("board never reached the REPL prompt; is something else using the port?")


def enter_raw(ser):
    # Ctrl-C stops anything in the foreground; Ctrl-A enters raw REPL.
    # No Ctrl-D in the normal REPL, so no soft reset: control keeps running.
    wait_for_prompt(ser)
    ser.write(b"\r\x03\x03")
    time.sleep(0.2)
    ser.reset_input_buffer()
    ser.write(b"\x01")
    read_until(ser, b"raw REPL; CTRL-B to exit\r\n>")


def run_code(ser, code):
    data = code.encode()
    for i in range(0, len(data), 256):
        ser.write(data[i:i + 256])
        time.sleep(0.01)
    ser.write(b"\x04")  # execute (buffer is non-empty, so this is not a reset)
    read_until(ser, b"OK")


def leave_raw(ser):
    ser.write(b"\x03")  # KeyboardInterrupt the print loop
    try:
        read_until(ser, b"\x04>", timeout=2.0)
    except RuntimeError:
        pass
    ser.write(b"\x02")  # back to the normal REPL


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (default: auto-detect Portenta)")
    ap.add_argument("--hz", type=float, default=50.0, help="sample rate (default 50)")
    ap.add_argument("--tag", default="", help="label added to the file name, e.g. id2_walk_dt05")
    ap.add_argument("--outdir", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "usb_logs"))
    ap.add_argument("--check", action="store_true", help="print 5 samples and exit, no file")
    args = ap.parse_args()

    port = args.port or find_port()
    ser = serial.Serial(port, 115200, timeout=0.1)
    enter_raw(ser)
    run_code(ser, BOARD_CODE % max(1, int(round(1000.0 / args.hz))))

    writer = None
    fh = None
    if not args.check:
        os.makedirs(args.outdir, exist_ok=True)
        name = time.strftime("%Y%m%d-%H%M%S") + ("_" + args.tag if args.tag else "") + ".csv"
        path = os.path.join(args.outdir, name)
        fh = open(path, "w", newline="")
        writer = csv.writer(fh)
        writer.writerow(["host_time"] + COLS)
        print("logging", port, "->", path, "(Ctrl-C to stop)")

    n = 0
    errors = 0
    no_robot = False
    t_status = time.time()
    line = b""
    try:
        while True:
            chunk = ser.read(ser.in_waiting or 1)
            now = time.time()
            if not chunk:
                continue
            line += chunk
            while b"\n" in line:
                raw, line = line.split(b"\n", 1)
                s = raw.decode(errors="replace").strip()
                if s.startswith("D,"):
                    vals = s[2:].split(",")
                    if len(vals) != len(COLS):
                        errors += 1
                        continue
                    n += 1
                    if args.check:
                        print(dict(zip(COLS, vals)))
                        if n >= 5:
                            raise KeyboardInterrupt
                    else:
                        writer.writerow(["%.4f" % now] + vals)
                elif s.startswith("H,"):
                    print("board robot:", s[2:])
                elif s:
                    # Board-side errors (E,...) or tracebacks, e.g. robot not in globals.
                    print("board:", s)
                    errors += 1
                    no_robot = no_robot or "NameError" in s
            if b"\x04>" in line:
                # Board code ended, i.e. it crashed (tracebacks were printed above).
                sys.exit("board loop stopped." + (
                    " main.py did not finish on the board (robot not defined)."
                    " Unplug/replug the board, wait ~10 s, and run again." if no_robot else ""))
            if not args.check and now - t_status > 2.0:
                print("\r%d samples, %d bad lines" % (n, errors), end="", flush=True)
                fh.flush()
                t_status = now
    except KeyboardInterrupt:
        pass
    finally:
        leave_raw(ser)
        ser.close()
        if fh:
            fh.close()
            print("\nsaved %d samples" % n)


if __name__ == "__main__":
    main()
