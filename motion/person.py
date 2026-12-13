
import statistics
import time
import numpy as np
from drive_hybrid import px, cam, obstacle_confirmed
from search import frame_angle
from vision_stub import detect_person          # later: from vision import detect_person
from move_log import logged_drive, undo_moves
from wellbeing import wellbeing_check
from config import (SPEED, SETTLE, FRAME_CX, KP, MAX_STEER, PULSE, PAN_ANGLES, PAN_SETTLE, SERVO_REVERSED,
                    STEP_T, DEG_PER_PAIR, TURN_TOL, MAX_TURN_TRIES,
                    STOP_US_CM, US_READS, CENTER_TOL_PX, LYING_LOOKS, LYING_VOTES, LOST_PERSON, MAX_PULSES)


#  seeing  same trick as look_stationary
def grab_frame():
    time.sleep(SETTLE)
    cam.capture_array()
    return cam.capture_array()

## check distance from obj
def us_distance():
    ds = []
    for _ in range(US_READS):
        d = px.ultrasonic.read()
        if d > 0:
            ds.append(d)
        time.sleep(0.02)
    return statistics.median(ds) if ds else None

## ??
def close_enough(p):
    centered = abs(p["cx"] - FRAME_CX) <= CENTER_TOL_PX
    d = us_distance()
    return (centered and d is not None and d <= STOP_US_CM), d

##??
def steer_for(cx):
    return float(np.clip(KP * (cx - FRAME_CX), -MAX_STEER, MAX_STEER))

##TEMPORARY - placeholder until Amit's detection is merged.""
def confirm_lying():
    votes, last = 0, None
    for _ in range(LYING_LOOKS):
        p = detect_person(grab_frame())
        if p is not None and p["lying"]:
            votes += 1
            last = p
    return last if votes >= LYING_VOTES else None

#  seeing  same trick as scan_with_pan
def scan_for_person():
    try:
        for pan in PAN_ANGLES:
            if SERVO_REVERSED:
                px.set_cam_pan_angle(-pan)
            else:
                px.set_cam_pan_angle(pan)
            time.sleep(PAN_SETTLE)                 # let the servo arrive
            p = confirm_lying()                    # detect a lying person
            if p is None:
                print(f"[person-scan] pan={pan:+d}: nobody lying")
                continue
            bearing = pan + frame_angle(p["cx"])
            print(f"[person-scan] pan={pan:+d}: lying person cx={p['cx']:.0f} -> bearing {bearing:+.1f} deg")
            return bearing
        return None
    finally:
        px.set_cam_pan_angle(0)
        time.sleep(PAN_SETTLE)


# Turn in place to face the person (same logic as turn_in_place in search.py)
def face_person(log, bearing):
    for _ in range(MAX_TURN_TRIES):
        if abs(bearing) <= TURN_TOL:
            return "aligned"                  
        if bearing > 0:
            side, direction = "R", +1
        else:
            side, direction = "L", -1
        pairs = max(1, round(abs(bearing) / DEG_PER_PAIR[side]))
        print(f"[face] bearing {bearing:+.1f} -> {pairs} pairs {side}")
        for _ in range(pairs):
            logged_drive(log, +SPEED, direction * MAX_STEER, STEP_T)
            logged_drive(log, -SPEED, -direction * MAX_STEER, STEP_T)
        px.set_dir_servo_angle(0)
        bearing = scan_for_person()
        if bearing is None:
            return "not_found"
    if abs(bearing) <= TURN_TOL:              
        return "aligned"
    return "need_turn"

#  seeing  same trick as look_stationary
def look_person():
    time.sleep(SETTLE)
    grab_frame()                      # stale frame from before stop() -> throw away
    return detect_person(grab_frame())

## pulse form hybride addpted with claude to log movment
def approach_pulse(log):
    lost = 0
    for _ in range(MAX_PULSES):
        #  LOOK (stopped)
        p = look_person()
        if p is None:
            lost += 1
            print(f"[pulse-p] miss {lost}/{LOST_PERSON}")
            if lost >= LOST_PERSON:
                return "lost"
            continue                  # robot is stopped -> safe to just look again

        lost = 0
        arrived, d = close_enough(p)
        print(f"[pulse-p] cx={p['cx']:.0f} us={'-' if d is None else f'{d:.0f}'}cm (stop at {STOP_US_CM})")

        # ARRIVED
        if arrived:
            print(f"[pulse-p] ARRIVED us={d:.0f}cm")
            return "arrived"

        # OBSTACLE: stopped -> we have time to confirm (2 readings)
        # checked BEFORE any motor command
        if obstacle_confirmed():
            print("[pulse-p] obstacle")
            return "obstacle"

        # MOVE: steer + one pulse + stop (logged)
        logged_drive(log, SPEED, steer_for(p["cx"]), PULSE)

    return "lost"


# the whole branch 
def handle_fallen_person(bearing):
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
