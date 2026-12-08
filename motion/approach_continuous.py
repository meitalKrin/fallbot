"""EXPERIMENT (8 Dec): continuous-drive approach to the person, kept for the
pulse-vs-continuous comparison in the report. Not used by person.py.

Findings: marker on the floor (27 px at 2 m) was NOT detected while driving -> drove ~1 s
blind each restart and overshot (stopped at 55-64 cm computed). The camera head also tilts
~2.4 deg (~24 px) while driving, so floor distance from moving frames is wrong.

Run from the repo root:  python3 experiments/approach_continuous.py
"""
import os
import sys
import time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "motion"))

from drive_hybrid import px, cam, SPEED, OBSTACLE_CM, obstacle_confirmed
from move_log import stop_logged, undo_moves
from person import (detect_person, grab_frame, close_enough, steer_for, scan_for_person,
                    face_person)

LOST_T = 1.0         # s without a detection -> stop and look stationary
MAX_RESTARTS = 3     # stationary re-finds allowed before "lost"
MAX_APPROACH_T = 30  # safety cap, s
RAMP_STEP, RAMP_T = 2, 0.05   # logged soft start: speed +2 every 50 ms (like soft_start())


def logged_soft_start(log, steer):
    """soft_start() with the wheels set and every ramp step logged."""
    px.set_dir_servo_angle(steer)
    for s in range(RAMP_STEP, SPEED + 1, RAMP_STEP):
        px.forward(s)
        time.sleep(RAMP_T)
        log.append((s, steer, RAMP_T, False))


def approach_continuous(log):
    """Continuous drive toward the person, logging one entry per loop iteration:
    the steer that was HELD since the previous iteration, for the dt that passed.
    Returns "arrived" / "lost" / "obstacle"."""
    t_start = time.monotonic()
    for restart in range(MAX_RESTARTS + 1):
        # stationary look first: sharp frame, decide the first steer
        p = detect_person(grab_frame())
        if p is None:
            print(f"[cont-p] stationary look: nobody (restart {restart})")
            return "lost"
        arrived, d = close_enough(p)
        if arrived:
            print(f"[cont-p] ARRIVED (stationary) us={d:.0f}cm")
            return "arrived"
        if obstacle_confirmed():
            return "obstacle"

        steer = steer_for(p["cx"])
        logged_soft_start(log, steer)
        t_cmd = time.monotonic()        # when the current command (SPEED, steer) began
        last_seen = t_cmd

        while True:
            p = detect_person(cam.capture_array())   # moving: no settle, no dropped frame
            now = time.monotonic()

            # close the segment that just ended: (SPEED, steer) was held for now - t_cmd
            log.append((SPEED, steer, now - t_cmd, False))
            dt_ms = (now - t_cmd) * 1000
            t_cmd = now

            if now - t_start > MAX_APPROACH_T:
                stop_logged(log)
                print("[cont-p] timeout")
                return "lost"

            if p is None:
                if now - last_seen > LOST_T:
                    stop_logged(log)
                    print(f"[cont-p] not seen for {LOST_T}s -> stop, look stationary")
                    break                   # -> next restart
                continue                    # keep the last command for now

            last_seen = now
            print(f"[cont-p] cx={p['cx']:.0f} y2={p['box'][3]:.0f} "
                  f"dt={dt_ms:.0f}ms")

            arrived, d = close_enough(p)
            if arrived:
                stop_logged(log)
                print(f"[cont-p] ARRIVED us={d:.0f}cm")
                return "arrived"

            d = px.ultrasonic.read()        # moving -> one reading is enough (like approach())
            if 0 < d < OBSTACLE_CM:
                stop_logged(log)
                print(f"[cont-p] obstacle d={d}")
                return "obstacle"

            steer = steer_for(p["cx"])
            px.set_dir_servo_angle(steer)
    return "lost"


if __name__ == "__main__":
    try:
        b = scan_for_person()
        print("bearing:", b)
        if b is not None:
            log = []
            if face_person(log, b) == "aligned":
                print("result:", approach_continuous(log))
            undo_moves(log)
    finally:
        px.stop()
        px.set_dir_servo_angle(0)
        cam.stop()
