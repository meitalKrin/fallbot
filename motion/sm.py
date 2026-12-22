import time
from drive_hybrid import px, cam               # the import runs the hardware init once
from patrol import patrol
from person import face_person, approach_pulse, confirm_lying
from move_log import undo_moves
from speech_stub import ask, listen, alert     # later: Amit's real speech + Twilio
from config import ANSWER_WAIT, RECHECK_EVERY


def run():
    state = "PATROL"
    i, laps, resume = 0, 0, False
    bearing = None
    ans = None
    log = []

    while state != "DONE":
        print(f"[fsm] {state}")
        match state:
            case "PATROL":
                result, bearing, i, laps = patrol(i, laps, resume)
                print(f"[fsm] patrol -> {result}")
                state = "PERSON" if result == "person" else "DONE"

            case "PERSON":                       
                faced = face_person(log, bearing)
                state = "GET_CLOSE" if faced == "aligned" else "ROLLBACK"

            case "GET_CLOSE":
                r = approach_pulse(log)          # "arrived" / "obstacle" / "lost"
                state = "CHECK" if r == "arrived" else "ROLLBACK"

            case "CHECK":                        # ANSWER_WAIT (10 s) to answer
                ask("Hello, I saw that you fell. Are you okay?")
                ans = listen(ANSWER_WAIT)
                # TODO (decision): "yes" but still lying -> next lap sees them again. ok?
                state = "ROLLBACK" if ans == "yes" else "CALL"

            case "CALL":
                alert("no answer" if ans is None else "said not ok")
                state = "WAIT_VISION"

            case "WAIT_VISION":                  # stay until vision sees no lying person
                # TODO (decision): no timeout - waits forever if the person stays in frame
                if confirm_lying() is None:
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
        cam.stop()