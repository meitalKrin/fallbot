"""
demo_fall.py - DEMO: test Amit's YOLO pose model on the robot (no patrol, no alerts, no calls).

Scenario:
  1. Lie on the floor in front of the robot (anywhere in the PAN_ANGLES range).
  2. Robot scans 0, -45, 45, -90, 90 with Amit's detector. The FIRST person box it sees
     (lying OR standing - from far a lying person is often classified wrong) becomes the target.
  3. Turns to face you, drives to you in pulses (follows any box), stops by ultrasonic (STOP_US_CM).
  4. Up close the model often loses you. After LOST_PERSON looks in a row with no box:
     ROTATION CHECK - the same frame rotated 0 / 90 CW / 90 CCW (like vision/webcam_test.py).
       found in a rotation -> lock that rotation and keep approaching
       not found in any    -> abort -> drive back
  5. Arrived -> "still lying?" tried in all 3 rotations.
       lying     -> ONE yes/no question in the terminal -> drive back
       not lying -> "you're OK" -> drive back

Rotation rule: in a 90-degree rotated image a lying person looks upright, so there the
detector's lying/standing answer is flipped. Boxes are mapped back to the normal 640x480
camera coordinates, so steering / "centered" / bearing always use the real image.

Run on the robot (sudo: the speaker amp only turns on as root; venv python: YOLO lives there):
  cd ~/fallbot/motion
  sudo ~/venv-vision/bin/python3 ../demo/demo_fall.py
"""
import sys
import time
from pathlib import Path

import cv2

# Amit's detector lives in ../vision, the motion code in ../motion -> add both to the import path
ROOT = Path(__file__).resolve().parent.parent
sys.path.append(str(ROOT / "vision"))
sys.path.append(str(ROOT / "motion"))
from detector import detect_person as yolo_detect      # loads the NCNN model once (a few seconds)

import person                                          # imports drive_hybrid -> px + cam init
from drive_hybrid import px, cam, obstacle_confirmed
from move_log import logged_drive, undo_moves
from search import frame_angle
from speech_stub import ask
from audio.speech import listen
from audio.call import alert
from config import (SPEED, PULSE, STOP_US_CM, LOST_PERSON, MAX_PULSES, ANSWER_WAIT,
                    PAN_ANGLES, PAN_SETTLE, SERVO_REVERSED, LYING_LOOKS, LYING_VOTES)

FRAME_W, FRAME_H = 640, 480

# same rotations as vision/webcam_test.py
ROTATIONS = [None, cv2.ROTATE_90_CLOCKWISE, cv2.ROTATE_90_COUNTERCLOCKWISE]
ROTATION_NAMES = ["0", "90cw", "90ccw"]
locked_rot = 0                                         # index into ROTATIONS used for normal looks

# recording: every frame the model sees, with its box, to vision/debug/demo_<time>.mp4
DEBUG_DIR = ROOT / "vision" / "debug"
DEBUG_DIR.mkdir(exist_ok=True)
VIDEO_PATH = DEBUG_DIR / f"demo_{time.strftime('%Y%m%d_%H%M%S')}.mp4"
video = cv2.VideoWriter(str(VIDEO_PATH), cv2.VideoWriter_fourcc(*"mp4v"), 3, (FRAME_W, FRAME_H))   # ~3 looks/sec


def unrotate_box(box, rot):
    """Box found in a rotated image -> the same box in the normal 640x480 camera image."""
    x1, y1, x2, y2 = box
    if ROTATIONS[rot] == cv2.ROTATE_90_CLOCKWISE:
        # rotated (x', y') = (H - y, x)  ->  x = y', y = H - x'
        return (y1, FRAME_H - x2, y2, FRAME_H - x1)
    if ROTATIONS[rot] == cv2.ROTATE_90_COUNTERCLOCKWISE:
        # rotated (x', y') = (y, W - x)  ->  x = W - y', y = x'
        return (FRAME_W - y2, x1, FRAME_W - y1, x2)
    return box


EDGE_PX = 8          # a box this close to the left/right frame edge is cut off by the edge


def to_real(q, rot):
    """One detected person in a rotated image -> normal camera coordinates + real-world lying flag."""
    if rot != 0:
        q["box"] = unrotate_box(q["box"], rot)
        q["cx"] = (q["box"][0] + q["box"][2]) / 2
        q["lying"] = not q["lying"]       # upright in a 90-degree image = lying in the real world
    q["rot"] = rot
    return q


def box_area(q):
    x1, y1, x2, y2 = q["box"]
    return (x2 - x1) * (y2 - y1)


def aim_x(q):
    """Where to steer (x pixel). Normally the box centre, like Meital's marker cx.
    If the box is cut by ONE side edge (e.g. only legs visible at the side),
    the rest of the body is beyond that edge -> aim at that edge, not at the legs."""
    x1, _, x2, _ = q["box"]
    left, right = x1 <= EDGE_PX, x2 >= FRAME_W - EDGE_PX
    if left and not right:
        return x1
    if right and not left:
        return x2
    return q["cx"]


def detect_bgr(frame, rot=0):
    """Run Amit's detect_person on the frame rotated by ROTATIONS[rot].
    Returns the BIGGEST person box in NORMAL camera coordinates with a REAL-world "lying"
    flag and an "aim" x for steering, or None."""
    # same conversion as Amit's detector.py / pi_debug.py: Pi camera array is R,G,B, YOLO wants B,G,R
    bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    img = bgr if ROTATIONS[rot] is None else cv2.rotate(bgr, ROTATIONS[rot])
    t = time.perf_counter()
    best = yolo_detect(img)
    ms = (time.perf_counter() - t) * 1000

    everyone = [] if best is None else [to_real(q, rot) for q in best.get("all", [best])]
    p = max(everyone, key=box_area) if everyone else None    # biggest box = closest / most of the body
    if p is not None:
        p["people"] = best["people"]
        p["aim"] = aim_x(p)

    ann = bgr.copy()                      # always record in the normal orientation
    for q in everyone:                    # the boxes NOT picked, in grey
        if q is not p:
            x1, y1, x2, y2 = [int(v) for v in q["box"]]
            cv2.rectangle(ann, (x1, y1), (x2, y2), (160, 160, 160), 1)
    if p is not None:
        x1, y1, x2, y2 = [int(v) for v in p["box"]]
        color = (0, 0, 255) if p["lying"] else (0, 255, 0)      # BGR: red = lying, green = not
        cv2.rectangle(ann, (x1, y1), (x2, y2), color, 3)
        cv2.putText(ann, f"lying={p['lying']} conf={p['conf']:.2f}", (x1 + 5, y1 + 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        ax = int(p["aim"])                # yellow line = where the robot steers to
        cv2.line(ann, (ax, 0), (ax, FRAME_H - 1), (0, 255, 255), 2)
    cv2.putText(ann, f"rot {ROTATION_NAMES[rot]}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    cv2.line(ann, (320, 0), (320, 479), (255, 255, 255), 1)    # image centre (FRAME_CX)
    video.write(ann)

    if p is None:
        print(f"  [yolo rot={ROTATION_NAMES[rot]}] {ms:.0f} ms  nobody")
    else:
        print(f"  [yolo rot={ROTATION_NAMES[rot]}] {ms:.0f} ms  lying={p['lying']} conf={p['conf']:.2f} "
              f"kps={p['kps']} seg={p['seg']} cx={p['cx']:.0f} aim={p['aim']:.0f} "
              f"area={box_area(p):.0f} people={p['people']}")
    return p


def detect_locked(frame):
    return detect_bgr(frame, locked_rot)


def look(rot):
    """One still look (robot stopped) at a given rotation."""
    time.sleep(person.SETTLE)
    person.grab_frame()                   # stale frame from before stop() -> throw away
    return detect_bgr(person.grab_frame(), rot)


def confirm_seen():
    """Scan helper: is there ANY person here (lying or standing)? LYING_VOTES of LYING_LOOKS frames.
    Returns the last box seen, preferring a lying one, or None."""
    votes, last, last_lying = 0, None, None
    for _ in range(LYING_LOOKS):
        p = detect_bgr(person.grab_frame(), 0)
        if p is not None:
            votes += 1
            last = p
            if p["lying"]:
                last_lying = p
    if votes < LYING_VOTES:
        return None
    return last_lying or last


def scan_any_box():
    """Like person.scan_for_person, but the first pan angle with ANY person box wins."""
    try:
        for pan in PAN_ANGLES:
            px.set_cam_pan_angle(-pan if SERVO_REVERSED else pan)
            time.sleep(PAN_SETTLE)                 # let the servo arrive
            p = confirm_seen()
            if p is None:
                print(f"[demo-scan] pan={pan:+d}: nobody")
                continue
            bearing = pan + frame_angle(p["aim"])
            print(f"[demo-scan] pan={pan:+d}: person (lying={p['lying']}) cx={p['cx']:.0f} "
                  f"-> bearing {bearing:+.1f} deg")
            return bearing
        return None
    finally:
        px.set_cam_pan_angle(0)
        time.sleep(PAN_SETTLE)


# person.py looks up the global names detect_person / scan_for_person each time a function runs,
# so swapping them here replaces the ArUco stub with the real model and makes face_person's
# re-scan use the any-box rule, without editing person.py
# (C analogy: overwriting a global function pointer)
person.detect_person = detect_locked
person.scan_for_person = scan_any_box


def rotation_check():
    """Lost the person: try 0 / 90 CW / 90 CCW. Returns the person found (with p["rot"]) or None."""
    print("[demo-rot] person lost -> rotation check")
    for rot in range(len(ROTATIONS)):
        p = look(rot)
        if p is not None:
            print(f"[demo-rot] found at rot={ROTATION_NAMES[rot]} (lying={p['lying']}) -> lock it")
            return p
    print("[demo-rot] not found in any rotation")
    return None


def approach_person(log):
    """Follow ANY person box (lying or standing) until close.
    Returns "arrived" / "lost" / "obstacle" / "max_pulses"."""
    global locked_rot
    misses = 0
    for _ in range(MAX_PULSES):
        p = look(locked_rot)
        if p is None:
            misses += 1
            print(f"[demo-approach] no box {misses}/{LOST_PERSON} (rot={ROTATION_NAMES[locked_rot]})")
            if misses < LOST_PERSON:
                continue                  # robot is stopped -> safe to look again
            p = rotation_check()
            if p is None:
                return "lost"
            locked_rot = p["rot"]

        misses = 0
        # lying body is long and gets cut by the frame edge -> its cx is not its centre.
        # "facing the person" = image centre falls inside the box
        d = person.us_distance()
        x1, _, x2, _ = p["box"]
        arrived = x1 <= person.FRAME_CX <= x2 and d is not None and d <= STOP_US_CM
        print(f"[demo-approach] cx={p['cx']:.0f} aim={p['aim']:.0f} lying={p['lying']} "
              f"us={'-' if d is None else f'{d:.0f}'}cm (stop at {STOP_US_CM})")
        if arrived:
            return "arrived"
        if obstacle_confirmed():          # checked before any motor command
            return "obstacle"
        logged_drive(log, SPEED, person.steer_for(p["aim"]), PULSE)   # Meital: KP * (x - 320), capped
    return "max_pulses"


def still_lying():
    """Arrived: is the person lying? Tries the locked rotation first, then the others.
    LYING_VOTES of LYING_LOOKS frames must say lying (real-world flag). Returns True/False."""
    order = [locked_rot] + [r for r in range(len(ROTATIONS)) if r != locked_rot]
    for rot in order:
        votes = 0
        for _ in range(LYING_LOOKS):
            p = detect_bgr(person.grab_frame(), rot)
            if p is not None and p["lying"]:
                votes += 1
        print(f"[demo-lying] rot={ROTATION_NAMES[rot]}: {votes}/{LYING_LOOKS} lying")
        if votes >= LYING_VOTES:
            return True
    return False


# TEMPORARY: play the recorded question through the robot HAT speaker
# tested on the robot: pygame stays silent, aplay works; the amp needs robot_hat's enable_speaker (run with sudo)
ASK_AUDIO = ROOT / "audio" / "ask_moti.wav"
UNCLEAR_AUDIO = ROOT / "audio" / "unclear_moti.wav"
UNCLEAR_AUDIO_MP3 = ROOT / "audio" / "unclear_moti.mp3"
ASK_AUDIO_MP3 = ROOT / "audio" / "ask_moti.mp3"


def play_audio(path, mp3=None):
    """Play a wav on the robot HAT speaker with aplay (waits until it ends).
    If the wav is missing but the mp3 exists, converts it once with ffmpeg.
    Never crashes the demo: on any error it just prints and continues."""
    import subprocess
    try:
        if not path.exists() and mp3 is not None and mp3.exists():
            print(f"[audio] converting {mp3.name} -> {path.name}")
            subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(mp3), str(path)], check=True)
        from robot_hat.device import enable_speaker         # HAT speaker amp is off until enabled
        enable_speaker()
        subprocess.run(["aplay", "-q", str(path)], check=True)
    except Exception as e:
        print(f"[audio] could not play {path.name}: {e}")


def ask_once():
    ask("Are you okay? (yes/no)")
    play_audio(ASK_AUDIO, ASK_AUDIO_MP3)
    ans = listen(ANSWER_WAIT)             # stub: type yes/no in the terminal, Enter = silence
    if ans == "unclear":
        play_audio(UNCLEAR_AUDIO,UNCLEAR_AUDIO_MP3)
        ans = listen(ANSWER_WAIT)
    if ans == "yes":
        print("[demo] answer: OK")
    elif ans == "no":
        print("[demo] answer: NOT OK")
        alert("said not ok")
    else:
        print("[demo] no answer")
        alert("no answer")
    return ans


def go_to_person(log, bearing):
    faced = person.face_person(log, bearing)
    if faced == "not_found":
        return "lost", None               # lost you while turning
    if faced != "aligned":
        return faced, None

    result = approach_person(log)
    if result != "arrived":
        return result, None

    if not still_lying():                 # arrived, but are you lying?
        return "not_lying", None
    return "arrived", ask_once()


def demo():
    print("[demo] lie down in front of the robot - scanning...")
    bearing = scan_any_box()
    if bearing is None:
        print("[demo] nobody seen -> nothing to do")
        return "nobody", None

    log = []
    result, answer = go_to_person(log, bearing)
    if result == "lost":
        print("[demo] lost you in every rotation -> abort mission")
    elif result == "not_lying":
        print("[demo] you're not lying -> you're OK")
    print(f"[demo] result={result} answer={answer} -> driving back ({len(log)} moves)")
    undo_moves(log)                       # not in finally: after Ctrl+C the robot must NOT drive
    return result, answer


if __name__ == "__main__":
    try:
        print("final:", demo())
    finally:
        px.stop()
        px.set_dir_servo_angle(0)
        px.set_cam_pan_angle(0)
        cam.stop()
        video.release()                   # without this the mp4 is unreadable
        print(f"video: {VIDEO_PATH}")
