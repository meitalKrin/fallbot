"""Fallen-person branch: find -> face -> approach -> check/alert -> undo moves.
Called from patrol() at a station (later: from main.py's state machine).

Rule of the whole file: EVERY wheel move after the person is seen is written to
`log`, otherwise undo_moves() can't bring the robot back.

Log entry = (speed, steer, dt, stop_after)
    speed      > 0 forward, < 0 backward
    steer      servo angle held during the move, deg
    dt         seconds the move lasted
    stop_after True if the robot stopped after this move (pulse / n-point step)
"""
import time
import numpy as np
from drive_hybrid import (px, cam, SPEED, SETTLE, FRAME_CX, KP, MAX_STEER, PULSE,
                          OBSTACLE_CM, obstacle_confirmed)
from search import (PAN_ANGLES, PAN_SETTLE, PAN_SIGN, frame_angle, drive, PAUSE,
                    STEP_T, DEG_PER_PAIR, TURN_TOL, MAX_TURN_TRIES)
from vision_stub import detect_person          # later: from vision import detect_person

# ---------- settings ----------
APPROACH_MODE = "continuous"   # "continuous" or "pulse" - switch to compare

CAM_H_CM = 17.0      # MEASURE: lens height above the floor, cm (floor_distance depends on it)
F_PX = 583           # focal length, px (same as search.py)
FRAME_CY = 240       # 480 / 2
STOP_CM = 120        # design: stop 1-1.5 m from the person (microphone, not blocking)

LYING_LOOKS = 5      # stationary frames per confirmation
LYING_VOTES = 3      # how many of them must say "lying"

LOST_T = 1.0         # continuous: s without a detection -> stop and look stationary
MAX_RESTARTS = 3     # continuous: stationary re-finds allowed before "lost"
LOST_PERSON = 3      # pulse: misses in a row -> "lost"
MAX_PULSES = 25      # pulse: safety cap
MAX_APPROACH_T = 30  # continuous: safety cap, s
RAMP_STEP, RAMP_T = 2, 0.05   # logged soft start: speed +2 every 50 ms (like soft_start())

# decision-flow timers, s
FAST_TEST = True     # True: all timers / 10 for testing at the desk
_k = 0.1 if FAST_TEST else 1.0
ANSWER_WAIT = 10
RECHECK_EVERY = 30 * _k
GET_UP_LIMIT = 300 * _k
REASSURE_EVERY = 60 * _k


# ================= 1. move log =================
def logged_drive(log, speed, steer, duration):
    """search.drive() (move, stop, pause) + remember it."""
    drive(speed, steer, duration)
    log.append((speed, steer, duration, True))


def stop_logged(log):
    """px.stop() and mark the last log entry as 'stopped after'."""
    px.stop()
    if log:
        speed, steer, dt, _ = log[-1]
        log[-1] = (speed, steer, dt, True)


def undo_moves(log):
    """Replay the log backwards: last move first, opposite speed, SAME steer.
    Same steer: reversing with the wheels at +20 retraces the arc that forward
    at +20 drew (a car backing out of a parking spot along its own tracks).

    Stops: forward run [A, B(stop), C] stopped between B and C. In reverse
    (C, B, A) that stop belongs BEFORE B - so we stop before any entry marked stop_after."""
    print(f"[undo] replaying {len(log)} moves")
    for speed, steer, dt, stop_after in reversed(log):
        if stop_after:
            px.stop()
            time.sleep(PAUSE)
        px.set_dir_servo_angle(steer)
        if speed > 0:
            px.backward(speed)
        else:
            px.forward(-speed)
        time.sleep(dt)
    px.stop()
    px.set_dir_servo_angle(0)
    log.clear()


# ================= 2. seeing =================
def grab_frame():
    """Robot must be stopped. Same trick as look_stationary: settle, drop one stale frame."""
    time.sleep(SETTLE)
    cam.capture_array()
    return cam.capture_array()


def floor_distance(y2):
    """Distance (cm) to where the person touches the floor, from the box's bottom edge.
    Pinhole + flat floor + tilt 0:  Z = CAM_H * F_PX / (y2 - FRAME_CY).
    y2 at/above the centre line = touching point at/above the horizon -> too far to tell."""
    if y2 <= FRAME_CY:
        return None
    return CAM_H_CM * F_PX / (y2 - FRAME_CY)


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


# ================= 3. moving toward the person =================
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
        z = floor_distance(p["box"][3])
        print(f"[pulse-p] cx={p['cx']:.0f} y2={p['box'][3]:.0f} z={"-" if z is None else f"{z:.0f}"}")
        if z is not None and z <= STOP_CM:
            print(f"[pulse-p] ARRIVED z={z:.0f}cm")
            return "arrived"
        if obstacle_confirmed():
            print("[pulse-p] obstacle")
            return "obstacle"
        logged_drive(log, SPEED, steer_for(p["cx"]), PULSE)
    return "lost"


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
        z = floor_distance(p["box"][3])
        if z is not None and z <= STOP_CM:
            print(f"[cont-p] ARRIVED (stationary) z={z:.0f}cm")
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
            z = floor_distance(p["box"][3])
            print(f"[cont-p] cx={p['cx']:.0f} y2={p['box'][3]:.0f} "
                  f"z={'-' if z is None else f'{z:.0f}'} dt={dt_ms:.0f}ms")

            if z is not None and z <= STOP_CM:
                stop_logged(log)
                print(f"[cont-p] ARRIVED z={z:.0f}cm")
                return "arrived"

            d = px.ultrasonic.read()        # moving -> one reading is enough (like approach())
            if 0 < d < OBSTACLE_CM:
                stop_logged(log)
                print(f"[cont-p] obstacle d={d}")
                return "obstacle"

            steer = steer_for(p["cx"])
            px.set_dir_servo_angle(steer)
    return "lost"


def approach_person(log):
    if APPROACH_MODE == "continuous":
        return approach_continuous(log)
    return approach_pulse(log)


# ================= 4. talking (Amit's side - stubs until his code exists) =================
def ask(text):
    print(f"[say] {text}")

def listen(timeout):
    """Stub: real version returns "yes" / "no" / None (silence) within timeout."""
    ans = input(f"[listen {timeout}s] yes/no/<enter>=silence: ").strip().lower()
    return ans or None

def alert(reason):
    print(f"[ALERT] {reason}")

def confirmed_ok():
    """Stub: real version = contact pressed 1 / replied to the SMS."""
    return input("[contact] all clear? y/n: ").strip().lower() == "y"


def still_lying():
    return confirm_lying() is not None


def stay_until_all_clear():
    """After an alert: stay, reassure every REASSURE_EVERY s, leave only on explicit confirmation."""
    while True:
        if confirmed_ok():
            ask("עזרה הגיעה. אני חוזר לסיור.")
            return
        ask("עזרה בדרך, אני נשאר איתך.")
        time.sleep(REASSURE_EVERY)


def wellbeing_check():
    """Decision flow. Returns "ok" (person got up) or "alerted" (help confirmed).
    Uses time.monotonic(): it never jumps if the system clock is changed (NTP sync on the Pi)."""
    ask("שלום, ראיתי שנפלת. אתה בסדר?")
    ans = listen(ANSWER_WAIT)
    if ans != "yes":                                   # "no" or silence
        alert("no answer" if ans is None else "said not ok")
        stay_until_all_clear()
        return "alerted"

    t0 = time.monotonic()
    while True:
        time.sleep(RECHECK_EVERY)
        if not still_lying():
            ask("טוב שקמת. אני חוזר לסיור.")
            return "ok"
        if time.monotonic() - t0 >= GET_UP_LIMIT:
            alert(f"still on the floor after {GET_UP_LIMIT:.0f}s")
            stay_until_all_clear()
            return "alerted"
        ask("אתה עדיין בסדר?")
        ans = listen(ANSWER_WAIT)
        if ans != "yes":
            alert("no answer on recheck" if ans is None else "said not ok on recheck")
            stay_until_all_clear()
            return "alerted"


# ================= 5. the whole branch =================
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

    result = approach_person(log)
    check = wellbeing_check() if result == "arrived" else None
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
