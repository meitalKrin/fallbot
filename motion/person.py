"""Fallen-person branch: find -> face -> approach -> wellbeing check -> undo moves.
Called from patrol() at a station (later: from main.py's state machine).

Rule: EVERY wheel move after the person is seen goes through move_log,
otherwise undo_moves() can't bring the robot back.
Approach is pulse-and-look: the camera steers (keeps the person centred), the
ultrasonic decides when to stop (STOP_US_CM). All knobs live in config.py.
"""
import statistics
import time
import numpy as np
from drive_hybrid import px, cam, SPEED, SETTLE, FRAME_CX, KP, MAX_STEER, PULSE, obstacle_confirmed
from search import PAN_ANGLES, PAN_SETTLE, PAN_SIGN, frame_angle, STEP_T, DEG_PER_PAIR, TURN_TOL, MAX_TURN_TRIES
from vision_stub import detect_person          # later: from vision import detect_person
from move_log import logged_drive, undo_moves
from wellbeing import wellbeing_check
from config import STOP_US_CM, US_READS, CENTER_TOL_PX, LYING_LOOKS, LYING_VOTES, LOST_PERSON, MAX_PULSES


# ================= seeing =================
def grab_frame():
    """Robot must be stopped. Same trick as look_stationary: settle, drop one stale frame."""
    time.sleep(SETTLE)
    cam.capture_array()
    return cam.capture_array()


def us_distance():
    """Median of US_READS ultrasonic readings, cm, or None if none was valid.
    robot_hat returns -1 (timeout, nothing within ~3.4 m) or -2 (error) for a bad reading."""
    ds = []
    for _ in range(US_READS):
        d = px.ultrasonic.read()
        if d > 0:
            ds.append(d)
        time.sleep(0.02)
    return statistics.median(ds) if ds else None


def close_enough(p):
    """Arrived = person in the middle of the image (so the ultrasonic points at them)
    AND the ultrasonic reads <= STOP_US_CM. Returns (arrived, d) - d for the log."""
    centered = abs(p["cx"] - FRAME_CX) <= CENTER_TOL_PX
    d = us_distance()
    return (centered and d is not None and d <= STOP_US_CM), d


def steer_for(cx):
    """Same P controller as steer_towards(), but returns the value without moving the servo."""
    return float(np.clip(KP * (cx - FRAME_CX), -MAX_STEER, MAX_STEER))


def confirm_lying():
    """Robot stopped. Returns the last 'lying' detection if >= LYING_VOTES of
    LYING_LOOKS frames say lying, else None."""
    votes, last = 0, None
    for _ in range(LYING_LOOKS):
        p = detect_person(grab_frame())
        if p is not None and p["lying"]:
            votes += 1
            last = p
    return last if votes >= LYING_VOTES else None


def scan_for_person():
    """Robot stopped. Pan the camera; return the bearing (deg, + = right) of a
    lying person, or None. Camera is always back at pan 0 on return."""
    try:
        for pan in PAN_ANGLES:
            px.set_cam_pan_angle(PAN_SIGN * pan)
            time.sleep(PAN_SETTLE)
            p = confirm_lying()
            if p is None:
                print(f"[person-scan] pan={pan:+d}: nobody lying")
                continue
            bearing = pan + frame_angle(p["cx"])
            print(f"[person-scan] pan={pan:+d}: lying person cx={p['cx']:.0f} -> bearing {bearing:+.1f}")
            return bearing
        return None
    finally:
        px.set_cam_pan_angle(0)
        time.sleep(PAN_SETTLE)


# ================= moving toward the person =================
def face_person(log, bearing):
    """Turn toward the person with LOGGED n-point pairs (copy of search.n_point_pairs,
    but every half-move goes through logged_drive). Returns "aligned" / "not_found" / "need_turn"."""
    for _ in range(MAX_TURN_TRIES):
        if abs(bearing) <= TURN_TOL:
            return "aligned"                    # approach steers out the rest
        side, direction = ("R", +1) if bearing > 0 else ("L", -1)
        pairs = max(1, round(abs(bearing) / DEG_PER_PAIR[side]))
        print(f"[face] bearing {bearing:+.1f} -> {pairs} pairs {side}")
        for _ in range(pairs):
            logged_drive(log, +SPEED, direction * MAX_STEER, STEP_T)
            logged_drive(log, -SPEED, -direction * MAX_STEER, STEP_T)
        px.set_dir_servo_angle(0)
        bearing = scan_for_person()
        if bearing is None:
            return "not_found"
    return "need_turn"


def approach_pulse(log):
    """Pulse-and-look. Every pulse = one logged move. Returns "arrived" / "lost" / "obstacle"."""
    lost = 0
    for _ in range(MAX_PULSES):
        p = detect_person(grab_frame())
        if p is None:
            lost += 1
            print(f"[pulse-p] miss {lost}/{LOST_PERSON}")
            if lost >= LOST_PERSON:
                return "lost"
            continue
        lost = 0
        arrived, d = close_enough(p)
        print(f"[pulse-p] cx={p['cx']:.0f} us={'-' if d is None else f'{d:.0f}'}cm (stop at {STOP_US_CM})")
        if arrived:
            print(f"[pulse-p] ARRIVED us={d:.0f}cm")
            return "arrived"
        if obstacle_confirmed():
            print("[pulse-p] obstacle")
            return "obstacle"
        logged_drive(log, SPEED, steer_for(p["cx"]), PULSE)
    return "lost"


# ================= the whole branch =================
def handle_fallen_person(bearing):
    """Returns (approach_result, check_result). Robot ends back where it started (roughly).
    Undo runs for every normal outcome - including lost/obstacle, since the way back is
    the way we came. Not on Ctrl+C / crash: then we only stop (the caller's finally)."""
    log = []
    faced = face_person(log, bearing)
    if faced != "aligned":
        print(f"[person] could not face the person ({faced})")
        undo_moves(log)
        return faced, None

    result = approach_pulse(log)
    check = wellbeing_check(lambda: confirm_lying() is not None) if result == "arrived" else None
    print(f"[person] approach={result} check={check} - going back ({len(log)} moves)")
    undo_moves(log)
    return result, check


if __name__ == "__main__":
    try:
        b = scan_for_person()
        print("bearing:", b)
        if b is not None:
            print("result:", handle_fallen_person(b))
    finally:
        px.stop()
        px.set_dir_servo_angle(0)
        cam.stop()
