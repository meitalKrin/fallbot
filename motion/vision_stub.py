## בדיקות
import cv2
from drive_hybrid import find_marker   

from config import PERSON_ID


def detect_person(frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)   # same as look_stationary()
    m = find_marker(gray, PERSON_ID)                 # from drive_hybrid import  
    if m is None:
        return None
    x1, y1 = m.min(axis=0)                           # min of each column: smallest x, smallest y
    x2, y2 = m.max(axis=0)
    return {"cx": float((x1 + x2) / 2 ), # center
            "box": (float(x1), float(y1), float(x2), float(y2)),   # plain floats, not numpy float32
            "lying": True}


if __name__ == "__main__":
    from drive_hybrid import cam
    import time
    try:
        for _ in range(20):
            print(detect_person(cam.capture_array()))
            time.sleep(0.3)
    finally:
        cam.stop()
