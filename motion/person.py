import statistics
import sys
import time
from pathlib import Path
import cv2
import numpy as np
from drive_hybrid import px, cam, obstacle_confirmed
from search import frame_angle
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # repo root, so vision/ is importable from motion/
from vision.detector import detect_person as yolo_detect      # Amit's YOLO
from move_log import logged_drive
from config import (SPEED, SETTLE, FRAME_CX, KP, MAX_STEER, PULSE, PAN_ANGLES, PAN_SETTLE, SERVO_REVERSED,
                    STEP_T, DEG_PER_PAIR, TURN_TOL, MAX_TURN_TRIES,
                    STOP_US_CM, US_READS, EDGE_PX, FRAME_W, LYING_LOOKS, LYING_VOTES, LYING_MIN_CONF, LYING_MIN_KPS, CAM_GIVES_RGB, LOST_PERSON, MAX_PULSES)


#  seeing  same trick as look_stationary
def grab_frame():
    time.sleep(SETTLE)
    cam.capture_array()
    return cam.capture_array()

# ---- rotations: up close YOLO often loses a lying person, but finds them when the image is
# ---- turned by 90 deg. Taken from Amit's demo/demo_fall.py (tested on the robot).
ROTATIONS = [None, cv2.ROTATE_90_CLOCKWISE, cv2.ROTATE_90_COUNTERCLOCKWISE]
ROTATION_NAMES = ["0", "90cw", "90ccw"]
FRAME_H = 480


## box found in a rotated image -> the same box in the normal 640x480 image
def unrotate_box(box, rot):
    x1, y1, x2, y2 = box
    if rot == 1:                                   # 90cw:  (x', y') = (H - y, x)
        return (y1, FRAME_H - x2, y2, FRAME_H - x1)
    if rot == 2:                                   # 90ccw: (x', y') = (y, W - x)
        return (FRAME_W - y2, x1, FRAME_W - y1, x2)
    return box


## where to steer: box centre, but if ONE side edge cuts the box the rest of the body is
## beyond that edge -> aim at the edge
def aim_x(box):
    x1, _, x2, _ = box
    left, right = x1 <= EDGE_PX, x2 >= FRAME_W - EDGE_PX
    if left and not right:
        return x1
    if right and not left:
        return x2
    return (x1 + x2) / 2


## camera array -> B,G,R, the order YOLO and cv2.imwrite want
def to_bgr(frame):
    return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR) if CAM_GIVES_RGB else frame.copy()


## everyone YOLO sees, in normal camera coordinates and with a real-world "lying" flag
def detect_all(frame, rot=0):
    img = to_bgr(frame)
    if ROTATIONS[rot] is not None:
        img = cv2.rotate(img, ROTATIONS[rot])
    best = yolo_detect(img)
    if best is None:
        return []
    people = []
    for q in best.get("all", [best]):
        box = unrotate_box(q["box"], rot)
        seg = q.get("seg", "-")
        if rot == 0:
            lying = q["lying"]
        else:
            # upright in a 90 deg image = lying. seg "-" = no body angle, only the box shape: up close
            # that is a guess, and flipping it called a standing person "lying"
            lying = not q["lying"] and seg != "-"
        people.append({"box": box, "aim": aim_x(box), "lying": lying, "rot": rot, "seg": seg,
                       "conf": q.get("conf", 0.0), "kps": q.get("kps", 0)})
    return people


## the one to drive to: lying first, then the biggest box. None if the list is empty
def pick(people):
    def key(q):
        x1, y1, x2, y2 = q["box"]
        return q["lying"], (x2 - x1) * (y2 - y1)
    return max(people, key=key, default=None)


## check distance from obj
def us_distance():
    ds = []
    for _ in range(US_READS):
        d = px.ultrasonic.read()
        if d > 0:
            ds.append(d)
        time.sleep(0.02)
    return statistics.median(ds) if ds else None

## arrived = facing the person (image centre is inside the box) AND ultrasonic <= STOP_US_CM.
## not "box centre near image centre": up close the frame edge cuts the box, so its centre moves
def close_enough(p):
    x1, _, x2, _ = p["box"]
    d = us_distance()
    return (x1 <= FRAME_CX <= x2 and d is not None and d <= STOP_US_CM), d

## x pixel -> steering angle
def steer_for(cx):
    return float(np.clip(KP * (cx - FRAME_CX), -MAX_STEER, MAX_STEER))

def describe(p):
    return f"lying={p['lying']} conf={p['conf']:.2f} kps={p['kps']} seg={p['seg']} rot={ROTATION_NAMES[p['rot']]}"


## is this really a fallen person? furniture gives a low confidence, few body points, or no body
## angle at all (seg "-": only a wide box, and a table is a wide box too)
def surely_lying(p):
    return (p["lying"] and p["seg"] != "-"
            and p["conf"] >= LYING_MIN_CONF and p["kps"] >= LYING_MIN_KPS)


## picture of what we decided is a fallen person, to check afterwards if it was one
## vision/debug/ is in .gitignore, so these stay on the robot
def save_picture(frame, p):
    try:
        folder = Path(__file__).resolve().parent.parent / "vision" / "debug"
        folder.mkdir(exist_ok=True)
        img = to_bgr(frame)
        x1, y1, x2, y2 = [int(v) for v in p["box"]]
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 0, 255), 3)
        cv2.putText(img, describe(p), (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
        name = folder / f"fall_{time.strftime('%Y%m%d_%H%M%S')}.jpg"
        cv2.imwrite(str(name), img)
        print(f"[person-scan] picture: {name}")
    except Exception as e:                            # a full disk must not stop the robot
        print(f"[person-scan] picture not saved: {e!r}")


## one frame, tried in every rotation until one of them shows the person
def look_in_rotations(frame, any_pose):
    for rot in range(len(ROTATIONS)):
        people = detect_all(frame, rot)
        if not any_pose:
            for q in people:
                if q["lying"] and not surely_lying(q):
                    print(f"[person-scan] rejected: {describe(q)}")
            people = [q for q in people if surely_lying(q)]
        p = pick(people)
        if p is not None:
            return p
    return None


## vote over LYING_LOOKS frames, >= LYING_VOTES must agree. returns the last detection or None
## any_pose=False: only a lying person counts. any_pose=True: any person counts
## stops as soon as the answer is known: nobody there = 3 frames, not 5
def confirm_person(any_pose=False):
    votes = 0
    for left in range(LYING_LOOKS - 1, -1, -1):       # left = frames still to come after this one
        frame = grab_frame()
        p = look_in_rotations(frame, any_pose)
        if p is not None:
            votes += 1
            if votes >= LYING_VOTES:
                if not any_pose:
                    save_picture(frame, p)
                return p
        if votes + left < LYING_VOTES:
            return None
    return None


## "lying" / "up" / "unknown". "unknown" = nobody seen, which is NOT the same as "got up"
def person_pose():
    standing = 0
    for rot in range(len(ROTATIONS)):
        lying, segs = 0, []
        for _ in range(LYING_LOOKS):
            p = pick(detect_all(grab_frame(), rot))
            if p is None:
                continue
            segs.append(p["seg"])
            if rot == 0 and not p["lying"]:
                standing += 1
            elif p["lying"]:
                lying += 1
        print(f"[pose] rot={ROTATION_NAMES[rot]}: {lying}/{LYING_LOOKS} lying, standing={standing}, seg={segs}")
        if lying >= LYING_VOTES:
            return "lying"
    return "up" if standing >= LYING_VOTES else "unknown"


#  seeing  same trick as scan_with_pan
def scan_people(any_pose):
    try:
        for pan in PAN_ANGLES:
            if SERVO_REVERSED:
                px.set_cam_pan_angle(-pan)
            else:
                px.set_cam_pan_angle(pan)
            time.sleep(PAN_SETTLE)                 # let the servo arrive
            p = confirm_person(any_pose)
            if p is None:
                print(f"[person-scan] pan={pan:+d}: nobody")
                continue
            bearing = pan + frame_angle(p["aim"])
            print(f"[person-scan] pan={pan:+d}: {describe(p)} aim={p['aim']:.0f} -> bearing {bearing:+.1f} deg")
            return bearing
        return None
    finally:
        px.set_cam_pan_angle(0)
        time.sleep(PAN_SETTLE)


## patrol scan: only a lying person counts. returns the bearing or None
def scan_for_person():
    return scan_people(any_pose=False)


## re-scan after a turn: we already know someone is lying here, so any person box is good enough
def rescan():
    return scan_people(any_pose=True)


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
        bearing = rescan()
        if bearing is None:
            return "not_found"
    if abs(bearing) <= TURN_TOL:              
        return "aligned"
    return "need_turn"

#  seeing  same trick as look_stationary
def look_person(rot=0):
    time.sleep(SETTLE)
    grab_frame()                      # stale frame from before stop() -> throw away
    return pick(detect_all(grab_frame(), rot))


## lost the person: try every rotation once
def rotation_check():
    for rot in range(len(ROTATIONS)):
        p = look_person(rot)
        if p is not None:
            print(f"[pulse-p] found again at rot={ROTATION_NAMES[rot]}")
            return p
    return None


## drive to the person in pulses, every move is logged
## returns "arrived" / "lost" / "obstacle" / "max_pulses"
def approach_pulse(log):
    lost = 0
    rot = 0                           # the rotation that currently works
    for _ in range(MAX_PULSES):
        #  LOOK (stopped)
        p = look_person(rot)
        if p is None:
            lost += 1
            print(f"[pulse-p] miss {lost}/{LOST_PERSON}")
            if lost < LOST_PERSON:
                continue              # robot is stopped -> safe to just look again
            p = rotation_check()
            if p is None:
                return "lost"
            rot = p["rot"]

        lost = 0
        arrived, d = close_enough(p)
        print(f"[pulse-p] aim={p['aim']:.0f} us={'-' if d is None else f'{d:.0f}'}cm (stop at {STOP_US_CM})")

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
        logged_drive(log, SPEED, steer_for(p["aim"]), PULSE)

    return "max_pulses"


# quick test: scan only (the full branch now lives in sm.py)
if __name__ == "__main__":
    try:
        print("bearing:", scan_for_person())
    finally:
        px.stop()
        px.set_dir_servo_angle(0)
        cam.stop()
