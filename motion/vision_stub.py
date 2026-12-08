"""Fake vision for testing without Amit's YOLO.
ArUco marker 9 (standing upright on the floor) = "a lying person".

Same return format as the real detect_person() will have, so later only the
import line in person.py changes:
    from vision_stub import detect_person   ->   from vision import detect_person
"""
import cv2
from drive_hybrid import find_marker   # hardware is already initialised by this import

PERSON_ID = 9


def detect_person(frame):
    """frame: 640x480 image straight from cam.capture_array().
    Returns None if nobody is seen, otherwise:
        {"cx": float,                      # centre x of the box, px
         "box": (x1, y1, x2, y2),          # px, y grows DOWN
         "lying": bool}
    """
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)   # same conversion as look_stationary()
    m = find_marker(gray, PERSON_ID)                 # 4x2 corners or None
    if m is None:
        return None
    x1, y1 = m.min(axis=0)                           # min of each column: smallest x, smallest y
    x2, y2 = m.max(axis=0)
    return {"cx": float((x1 + x2) / 2),
            "box": (float(x1), float(y1), float(x2), float(y2)),   # plain floats, not numpy float32
            "lying": True}


if __name__ == "__main__":
    # quick test: hold marker 9 in front of the camera
    from drive_hybrid import cam
    import time
    try:
        for _ in range(20):
            print(detect_person(cam.capture_array()))
            time.sleep(0.3)
    finally:
        cam.stop()
