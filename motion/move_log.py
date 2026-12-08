"""Move log: every wheel move is written down so it can be undone in reverse.
Used by person.py (go to a fallen person and come back); patrol can use it too.

Log entry = (speed, steer, dt, stop_after)
    speed      > 0 forward, < 0 backward
    steer      servo angle held during the move, deg
    dt         seconds the move lasted
    stop_after True if the robot stopped after this move (pulse / n-point step)
"""
import time
from drive_hybrid import px
from search import drive, PAUSE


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
