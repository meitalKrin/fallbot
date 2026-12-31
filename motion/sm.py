import time
from config import (ANSWER_WAIT, RECHECK_EVERY, GET_UP_LIMIT, REALERT_EVERY, ALERT_RETRY, MAX_ALERTS,
                    CLEAR_AFTER, UP_CHECKS, RECOVER_WAIT, ROUTE)
from voice import ask, listen, alert           # first, so a missing .env stops us before the motors start
from drive_hybrid import px, cam               # the import runs the hardware init once
from patrol import patrol, people_check, find_route_marker, return_to_route
from person import face_person, approach_pulse, person_pose

# Rule: once someone was seen lying, the robot goes back to patrol only if
#   - it sees them up, UP_CHECKS checks in a row, or
#   - they said "yes" twice and are not seen lying, or
#   - the family was alerted and nobody was seen for CLEAR_AFTER.
# "I can't see them" alone is never a reason to leave without asking.
# The only way out of the program is Ctrl+C (or MAX_LAPS in config.py, for tests).


## ask and wait for an answer. anything but yes / no -> asks once more: Google sometimes hears
## nothing although the person did answer. returns "yes" / "no" / None
def question(text):
    ask(text)
    ans = listen(ANSWER_WAIT)
    if ans == "unclear":
        ask("I did not understand. Are you okay?", "unclear")
        ans = listen(ANSWER_WAIT)
    elif ans is None:
        ask(text)
        ans = listen(ANSWER_WAIT)
    return ans if ans in ("yes", "no") else None     # twice without an answer = no answer


def run():
    state = "PATROL"
    i, laps = 0, 0
    bearing = None
    reason = None                                # why we alert
    alerts = 0                                   # alerts that got through, for the current fall
    alert_failed = False                         # the last alert did not get through
    ups = 0                                      # checks in a row that saw them up
    t_ok = t_alert = t_seen = 0.0                # said yes / last alert / last seen lying
    log = []

    while state != "DONE":
        print(f"[fsm] {state}")
        match state:
            case "PATROL":
                result, bearing, i, laps = patrol(i, laps)
                print(f"[fsm] patrol -> {result}")
                alerts, alert_failed, ups = 0, False, 0
                if result == "person":
                    state = "PERSON"
                elif result == "done":           # MAX_LAPS
                    state = "DONE"
                else:                            # "lost" / "stuck"
                    if result == "stuck":        # this way is blocked -> try the next station
                        i = (i + 1) % len(ROUTE)
                    state = "RECOVER"

            case "RECOVER":                      # never give up: look for a person, then for any marker
                bearing = people_check("while lost")
                if bearing is not None:
                    state = "PERSON"
                else:
                    time.sleep(RECOVER_WAIT)
                    found = find_route_marker(i)
                    if found is not None:
                        i = found
                    state = "PATROL"             # nothing found -> patrol turns 180 and searches

            case "PERSON":                       # turn to face them
                faced = face_person(log, bearing)
                print(f"[fsm] face -> {faced}")
                # not facing them -> still ask, from here
                state = "GET_CLOSE" if faced == "aligned" else "CHECK"

            case "GET_CLOSE":
                r = approach_pulse(log)          # "arrived" / "obstacle" / "lost" / "max_pulses"
                print(f"[fsm] approach -> {r}")
                state = "CHECK"                  # could not get close -> still ask, from here

            case "CHECK":                        # two tries of ANSWER_WAIT (10 s) to answer
                ans = question("Hello, I saw that you fell. Are you okay?")
                if ans == "yes":
                    t_ok = time.monotonic()
                    state = "WAIT_UP"
                else:
                    reason = "no answer" if ans is None else "said not ok"
                    state = "CALL"

            case "WAIT_UP":                      # said yes: make sure they really get up
                time.sleep(RECHECK_EVERY)
                pose = person_pose()             # "lying" / "up" / "unknown"
                ups = ups + 1 if pose == "up" else 0
                print(f"[fsm] pose -> {pose} (up {ups}/{UP_CHECKS})")
                if ups >= UP_CHECKS:
                    state = "RETURN"
                elif pose == "up":
                    pass                         # looks good -> check once more
                elif time.monotonic() - t_ok >= GET_UP_LIMIT:
                    reason = "said ok but did not get up"
                    state = "CALL"
                else:
                    ans = question("Are you still okay?")
                    if ans != "yes":
                        reason = "no answer on recheck" if ans is None else "said not ok on recheck"
                        state = "CALL"
                    elif pose == "unknown":      # said yes twice and not seen lying
                        state = "RETURN"
                    # else: yes but still lying -> stays in WAIT_UP until GET_UP_LIMIT

            case "CALL":
                alert_failed = not alert(reason)
                t_alert = t_seen = time.monotonic()
                if not alert_failed:
                    alerts += 1
                state = "WAIT_VISION"

            case "WAIT_VISION":                  # alerted: stay with them
                pose = person_pose()
                now = time.monotonic()
                ups = ups + 1 if pose == "up" else 0
                print(f"[fsm] pose -> {pose} (up {ups}/{UP_CHECKS})")
                if pose == "lying":
                    t_seen = now
                if ups >= UP_CHECKS:
                    state = "RETURN"
                elif alert_failed:               # nobody knows yet -> keep trying, no limit
                    time.sleep(ALERT_RETRY)
                    if pose != "up":
                        state = "CALL"
                elif pose == "lying" and alerts < MAX_ALERTS and now - t_alert >= REALERT_EVERY:
                    reason = "still on the floor"
                    state = "CALL"
                elif now - t_seen >= CLEAR_AFTER:
                    state = "RETURN"
                else:
                    time.sleep(RECHECK_EVERY)    # stays in WAIT_VISION

            case "RETURN":                       # back until we see a marker, then patrol from it
                i = return_to_route(log, i)      # also clears log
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
