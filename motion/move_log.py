
import time
from drive_hybrid import px
from search import drive
from config import PAUSE


def logged_drive(log, speed, steer, duration):
    drive(speed, steer, duration)
    log.append((speed, steer, duration, True))


## the log is a stack: the last move is undone first and popped.
## n=None -> undo everything, n=3 -> only the last 3 (the rest stays in the log)
def undo_moves(log, n=None):
    if n is None or n > len(log):
        n = len(log)
    print(f"[undo] undoing {n} of {len(log)} moves")
    for _ in range(n):
        speed, steer, dt, stop_after = log.pop()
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
