##imports
import sys                        # command-line args (target id)
import time                       # sleep, timing pulses
import cv2                        # ArUco detection, grayscale conversion
import numpy as np                # math
from picamera2 import Picamera2   # the camera
from picarx import Picarx         # motors, steer

##constants: all in config.py
from config import (STOP_SIDE, MAX_STEER, KP, SPEED, OBSTACLE_CM, PULSE, SETTLE,
                    FRAME_CX, LOST_PULSE, LOST_CONT, NEAR_SIDE, FAR_SIDE)

##hardware  init
px = Picarx()
## point to center pos
px.set_cam_pan_angle(0)
px.set_cam_tilt_angle(0)
px.set_dir_servo_angle(0)
##turn on camra
cam = Picamera2()
cam.configure(
    cam.create_preview_configuration(
        main={
            "format": "RGB888",
            "size": (640, 480)
        }
    )
)
cam.start()
# Allow camera to warm up
time.sleep(2)

## acrumarker
det = cv2.aruco.ArucoDetector(
    cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
    cv2.aruco.DetectorParameters()) ## ArucoDetector to control the behavior and thresholds of ArUco marker

##functions


##return every marker in the frame: {id: corners (4x2)}
def find_markers(gray):
    corners, marker_ids, _ = det.detectMarkers(gray)  # returns 3 values: corners, ids, rejected
    if marker_ids is None:                             # no markers in frame at all
        return {}
    marker_ids = marker_ids.reshape(-1)                # OpenCV 4 gives (N,1), OpenCV 5 gives (N,) -> always (N,)
    return {int(marker_ids[k]): corners[k][0] for k in range(len(marker_ids))}

##return marker corners
def find_marker(gray, target_id):  # return corners (4x2) of the marker with this id, or None
    return find_markers(gray).get(target_id)

##calc side ( distance from marker)
def measure(m):
    cx = m[:, 0].mean()
    side = np.mean([np.linalg.norm(m[k] - m[(k + 1) % 4]) for k in range(4)]) ##mean size or  the side of the marker
    return cx, side
##alighn the car to the marker
def steer_towards(cx):
    steer = float(np.clip(KP * (cx - FRAME_CX), -MAX_STEER, MAX_STEER))##math with claude in the documntion
    px.set_dir_servo_angle(steer)
    return steer
## robot must already be stopped: wait for settle, drop one stale frame, return {id: corners} of all markers
def look_stationary_all():
    time.sleep(SETTLE)
    cam.capture_array()
    gray = cv2.cvtColor(cam.capture_array(), cv2.COLOR_BGR2GRAY)
    return find_markers(gray)

## same, for one marker: corners (4x2) or None USED IN PULSE
def look_stationary(target_id):
    return look_stationary_all().get(target_id)

def obstacle_confirmed(): ## run  2 times to check for an obstical  (the ultrasonic sometimes gives a “jumping” reading that isn’t real in the math doc )
    hits = 0
    for _ in range(2):
        d = px.ultrasonic.read()
        hits += (0 < d < OBSTACLE_CM)
        time.sleep(0.02)
    return hits == 2
## lowers the camera shake
def soft_start():
    for s in range(0, SPEED + 1, 2):
        px.forward(s); time.sleep(0.05)


def approach(target_id):
    """Drive to marker target_id. Returns "arrived", "lost" or "obstacle"."""
    mode = "pulse"
    seen = False
    lost = 0
    t_prev = None
    while True:

        ## PULSE  MODE
        if mode == "pulse":
            m = look_stationary(target_id)
            if m is None:
                lost += 1
                if lost >= LOST_PULSE:
                    px.stop()
                    print(f"[pulse] marker {target_id} lost after {lost} looks - stopping")
                    return "lost"
                continue
            lost = 0        # miss count starts over
            seen = True     # seen at least once
            cx, side = measure(m)
            steer_towards(cx)
            print(f"[pulse] cx={cx:.0f} side={side:.0f}")

            # ARRIVED
            if side >= STOP_SIDE:
                px.stop()
                print(f"[pulse] ARRIVED side={side:.0f}")
                return "arrived"

            # OBSTACLE (checked before ANY command that moves the motors)
            if obstacle_confirmed():
                px.stop()
                print("[pulse] obstacle - stopping")
                return "obstacle"

            ## pulse → continuous
            if side >= NEAR_SIDE:
                mode = "continuous"
                lost = 0
                print(f"[pulse] -> continuous side={side:.0f}")
                soft_start()
                continue

            # PULSE
            px.forward(SPEED)
            time.sleep(PULSE)
            px.stop()

        ## CONTINUOUS MODE
        else: ## __ code made by claude__ ##
            # loop time measurement
            now = time.monotonic()
            dt_ms = (now - t_prev) * 1000 if t_prev is not None else 0.0
            t_prev = now

            #  robot is moving -> no SETTLE, no dropped frame
            gray = cv2.cvtColor(cam.capture_array(), cv2.COLOR_BGR2GRAY)
            m =  find_marker(gray, target_id)

            # OBSTACLE: checked on EVERY frame, also when the marker is not seen - someone who
            # steps in front of the camera hides the marker. moving -> ONE reading is enough
            d = px.ultrasonic.read()
            if 0 < d < OBSTACLE_CM:
                px.stop()
                print(f"[cont] obstacle d={d:.0f} - stopping")
                return "obstacle"

            if m is None:
                lost += 1
                if lost >= LOST_CONT:
                    px.stop()
                    mode = "pulse"
                    lost = 0
                    t_prev = None
                    print(f"[cont] lost {LOST_CONT} frames -> pulse")
                continue

            lost = 0
            cx, side = measure(m)
            print(f"[cont] cx={cx:.0f} side={side:.0f} dt={dt_ms:.0f}ms")

            # ARRIVED
            if side >= STOP_SIDE:
                px.stop()
                print(f"[cont] ARRIVED side={side:.0f}")
                return "arrived"

            # too far for driving + looking together -> back to pulses
            if side < FAR_SIDE:
                px.stop()
                mode = "pulse"
                t_prev = None
                print(f"[cont] -> pulse side={side:.0f}")
                continue

            # MOVE (last, after all the checks)
            steer_towards(cx)
            px.forward(SPEED)



if __name__ == "__main__":
    target = int(sys.argv[1]) if len(sys.argv) > 1 else 0   # python drive_hybrid.py 2 -> marker 2
    try:
        result = approach(target)
        print("result:", result)
    finally:
        px.stop()
        px.set_dir_servo_angle(0)
        cam.stop()
