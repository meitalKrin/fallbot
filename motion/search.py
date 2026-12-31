
import sys
import time
from drive_hybrid import look_stationary, look_stationary_all, measure, px, cam
from config import (FRAME_CX, DEG_PER_PX, SPEED, MAX_STEER, PAN_ANGLES, PAN_SETTLE, SERVO_REVERSED, STEP_T,
                    DEG_PER_PAIR, TURN_TOL, MAX_TURN_TRIES, PAUSE, HALF_TURN)

def frame_angle(cx):
    return (cx - FRAME_CX) * DEG_PER_PX
## look for target marker
def scan_with_pan(target_id):
    try:
        for pan in PAN_ANGLES:
            if SERVO_REVERSED:
                px.set_cam_pan_angle(-pan)
            else:
                px.set_cam_pan_angle(pan)
            time.sleep(PAN_SETTLE)                 # let the servo arrive
            m = look_stationary(target_id)         # settle, drop stale frame, detect
            if m is None:
                print(f"[scan] pan={pan:+d}: no marker {target_id}")
                continue
            cx, side = measure(m)
            bearing = pan + frame_angle(cx)
            print(f"[scan] pan={pan:+d}: marker {target_id} cx={cx:.0f} side={side:.0f} -> bearing {bearing:+.1f} deg")
            return bearing
        return None
    finally:
        px.set_cam_pan_angle(0)                  
        time.sleep(PAN_SETTLE)

## one sweep that looks for ALL the ids together (one frame already holds every marker in it).
## ids: best one first. the best one ends the sweep at once, otherwise the best of what was seen.
## returns the marker id or None
def scan_for_any(ids):
    seen = set()
    try:
        for pan in PAN_ANGLES:
            px.set_cam_pan_angle(-pan if SERVO_REVERSED else pan)
            time.sleep(PAN_SETTLE)                 # let the servo arrive
            seen.update(look_stationary_all())
            if ids[0] in seen:
                break
    finally:
        px.set_cam_pan_angle(0)
        time.sleep(PAN_SETTLE)
    best = next((k for k in ids if k in seen), None)
    print(f"[scan] looking for {ids}: seen {sorted(seen)} -> {best}")
    return best

## basic drive func
def drive(speed, steer, duration):
    px.set_dir_servo_angle(steer)
    if speed > 0: px.forward(speed)
    else: px.backward(-speed)
    time.sleep(duration); px.stop(); time.sleep(PAUSE)    
## turn in place pairs
def n_point_pairs(pairs, step_t, direction):  
    for p in range(pairs):
        drive(+SPEED, direction*MAX_STEER, step_t)
        drive(-SPEED, -direction*MAX_STEER, step_t)
    px.set_dir_servo_angle(0)
## added alignment fix with claude 
def turn_in_place(target_id):
    for attempt  in range(MAX_TURN_TRIES + 1):   # +1: the last round only checks the last turn
        bearing = scan_with_pan(target_id)
        if bearing is None:
            return  "not_found"
        if abs(bearing)  <= TURN_TOL:
            return "aligned"
        if attempt == MAX_TURN_TRIES:
            break
        if bearing > 0:
            side, direction = "R", +1
        else:
           side, direction = "L", -1
        pairs = max(1, round(abs(bearing) / DEG_PER_PAIR[side]))
        n_point_pairs(pairs, STEP_T, direction)
    return  "need_turn"

## writin with claude 
def search_360(target_id, after_turn=None):
    turn = turn_in_place(target_id)
    if turn != "not_found":
        return turn
    pairs = round(HALF_TURN / DEG_PER_PAIR["L"])     # 180/32 = 5.6 -> 6 pairs
    print(f"[search] marker {target_id} not around - turning ~180 deg ({pairs} pairs left)")
    n_point_pairs(pairs, STEP_T, -1)
    if after_turn is not None:
        after_turn()
    return turn_in_place(target_id)

if __name__ == "__main__":
    target = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    try:
        print("result:", turn_in_place(target))
    finally:
        px.stop()
        px.set_dir_servo_angle(0)
        px.set_cam_pan_angle(0)
        cam.stop()
