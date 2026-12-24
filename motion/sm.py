import time
from drive_hybrid import px, cam               # the import runs the hardware init once
from patrol import patrol
from person import face_person, approach_pulse, person_pose
from move_log import undo_moves
from speech_stub import ask, listen, alert     # later: Amit's real speech + Twilio
from config import (ANSWER_WAIT, RECHECK_EVERY, GET_UP_LIMIT,
                    REALERT_EVERY, MAX_ALERTS, CLEAR_AFTER)

# Rule: once someone was seen lying, the robot goes back to patrol only if
#   - it sees them up, or
#   - they said "yes" twice and are not seen lying, or
#   - the family was alerted and nobody was seen for CLEAR_AFTER.
# "I can't see them" alone is never a reason to leave without asking.


def run():
    state = "PATROL"
    i, laps, resume = 0, 0, False
    bearing = None
    reason = None                                # why we alert
    alerts = 0                                   # alerts sent for the current fall
    t_ok = t_alert = t_seen = 0.0                # said yes / last alert / last seen lying
    log = []

    while state != "DONE":
        print(f"[fsm] {state}")
        match state:
            case "PATROL":
                result, bearing, i, laps = patrol(i, laps, resume)
                print(f"[fsm] patrol -> {result}")
                alerts = 0
                state = "PERSON" if result == "person" else "DONE"

            case "PERSON":                       # turn to face them
                faced = face_person(log, bearing)
                print(f"[fsm] face -> {faced}")
                # not facing them -> still ask, from here
                state = "GET_CLOSE" if faced == "aligned" else "CHECK"

            case "GET_CLOSE":
                r = approach_pulse(log)          # "arrived" / "obstacle" / "lost" / "max_pulses"
                print(f"[fsm] approach -> {r}")
                state = "CHECK"                  # could not get close -> still ask, from here

            case "CHECK":                        # ANSWER_WAIT (10 s) to answer
                ask("Hello, I saw that you fell. Are you okay?")
                ans = listen(ANSWER_WAIT)
                if ans == "yes":
                    t_ok = time.monotonic()
                    state = "WAIT_UP"
                else:
                    reason = "no answer" if ans is None else "said not ok"
                    state = "CALL"

            case "WAIT_UP":                      # said yes: make sure they really get up
                time.sleep(RECHECK_EVERY)
                pose = person_pose()             # "lying" / "up" / "unknown"
                print(f"[fsm] pose -> {pose}")
                if pose == "up":
                    state = "ROLLBACK"
                elif time.monotonic() - t_ok >= GET_UP_LIMIT:
                    reason = "said ok but did not get up"
                    state = "CALL"
                else:
                    ask("Are you still okay?")
                    ans = listen(ANSWER_WAIT)
                    if ans != "yes":
                        reason = "no answer on recheck" if ans is None else "said not ok on recheck"
                        state = "CALL"
                    elif pose == "unknown":      # said yes twice and not seen lying
                        state = "ROLLBACK"
                    # else: yes but still lying -> stays in WAIT_UP until GET_UP_LIMIT

            case "CALL":
                alert(reason)
                alerts += 1
                t_alert = t_seen = time.monotonic()
                state = "WAIT_VISION"

            case "WAIT_VISION":                  # alerted: stay with them
                pose = person_pose()
                now = time.monotonic()
                print(f"[fsm] pose -> {pose}")
                if pose == "lying":
                    t_seen = now
                if pose == "up":
                    state = "ROLLBACK"
                elif pose == "lying" and alerts < MAX_ALERTS and now - t_alert >= REALERT_EVERY:
                    reason = "still on the floor"
                    state = "CALL"
                elif now - t_seen >= CLEAR_AFTER:
                    state = "ROLLBACK"
                else:
                    time.sleep(RECHECK_EVERY)    # stays in WAIT_VISION

            case "ROLLBACK":                     # back to where the branch started
                undo_moves(log)                  # also clears log
                resume = True
                state = "PATROL"

            case _:
                raise ValueError(f"unknown state {state}")   # typo in a state name


if __name__ == "__main__":
    try:
        run()
    finally:                                     # any exit, crash or Ctrl+C -> motors off
        px.stop()
        px.set_dir_servo_angle(0)
        px.set_cam_pan_angle(0)
        cam.stop()
