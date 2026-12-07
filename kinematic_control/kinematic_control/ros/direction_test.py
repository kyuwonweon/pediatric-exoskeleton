"""UNWORN bench test: push ONE motor with a small + torque and see which way the angle moves.

    /usr/bin/python3 -m kinematic_control.ros.direction_test 2            # board id 2, +0.3 Nm, 1 s
    /usr/bin/python3 -m kinematic_control.ros.direction_test 2 --Nm -0.3

Needs the PhaseTorque launch running, the motor group enabled, and phase_controller_node NOT running
(two senders would fight). Stops early if the arm moves > 25 deg, telemetry goes quiet for 0.3 s,
or on Ctrl-C; always ends with torque-off frames.
"""
import argparse
import time

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("id", type=int, choices=(1, 2))
    ap.add_argument("--Nm", type=float, default=0.3)
    ap.add_argument("--seconds", type=float, default=1.0)
    ap.add_argument("--relay_port", type=int, default=12347)
    ap.add_argument("--yes", action="store_true", help="skip the confirmation")
    a = ap.parse_args()
    if not 0 < abs(a.Nm) <= 0.4 or not 0 < a.seconds <= 2:
        raise SystemExit("refused: |Nm| must be <= 0.4 and seconds <= 2")

    import rclpy
    from std_msgs.msg import Float64MultiArray

    from kinematic_control.ros.torque_sender import TorqueSender

    rclpy.init()
    node = rclpy.create_node("direction_test")
    state, ctrl = [], []
    node.create_subscription(Float64MultiArray, f"/robot_state_CubeMars_id{a.id}",
                             lambda m: state.append((time.monotonic(), m.data[1])), 50)
    node.create_subscription(Float64MultiArray, f"/ctrl_state_CubeMars_id{a.id}",
                             lambda m: ctrl.append((time.monotonic(), m.data[2])), 50)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.005)

    try:
        spin(3.0)
        if node.count_publishers("/phase_ctrl/left") or node.count_publishers("/phase_ctrl/right"):
            raise SystemExit("refused: stop phase_controller_node first")
        recent = [x for t, x in state if t > time.monotonic() - 1.0]
        if len(recent) < 10:
            raise SystemExit(f"refused: no telemetry from id{a.id}")
        if np.ptp(recent) > 2.0:
            raise SystemExit("refused: arm is moving, let it hang still")
        if not a.yes:
            print(f"id{a.id}: pushing {a.Nm:+.2f} Nm for up to {a.seconds:.1f} s.")
            if input("Nobody wearing it, arm clear? type yes: ").strip() != "yes":
                raise SystemExit("cancelled")
            state.clear()
            spin(0.5)
            recent = [x for _, x in state]
            if len(recent) < 5 or np.ptp(recent) > 2.0:
                raise SystemExit("refused: no telemetry or arm moving after confirmation")
        start = float(np.median(recent))
        sender, t0, why, peak = TorqueSender(relay=("127.0.0.1", a.relay_port)), time.monotonic(), "time up", 0.0
        ctrl.clear()
        try:
            while (t := time.monotonic() - t0) < a.seconds:
                if time.monotonic() - state[-1][0] > 0.3:
                    why = "telemetry stopped"
                    break
                move = state[-1][1] - start
                peak = move if abs(move) > abs(peak) else peak
                if abs(move) > 25:
                    why = "moved > 25 deg"
                    break
                sender.send(a.id, a.Nm * min(1.0, t / 0.3), True)   # 0.3 s ramp
                spin(0.02)
        finally:
            for _ in range(5):
                sender.send(a.id, 0.0, False)
                time.sleep(0.02)
        applied = max((x for _, x in ctrl), key=abs, default=0.0)
        print(f"ended: {why}. angle {start:+.1f} deg, biggest move {peak:+.1f} deg, board applied {applied:+.2f} Nm")
        if abs(applied) < 0.5 * abs(a.Nm):
            print("NO RESULT: the board did not apply the torque (enabled? max_torque? timeout?)")
        elif abs(peak) < 2:
            print("NO RESULT: it did not move enough to tell")
        elif peak * a.Nm > 0:
            print("Torque and angle AGREE. Now confirm BY EYE: with + torque the thigh arm moved FORWARD.")
        else:
            print("OPPOSITE: torque pushes against the angle's + direction. DO NOT WEAR with torque on.")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
