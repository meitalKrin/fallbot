
import time
from drive_hybrid import px
from search import drive
from config import PAUSE


def logged_drive(log, speed, steer, duration):
    drive(speed, steer, duration)
    log.append((speed, steer, duration, True))


def undo_moves(log):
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
