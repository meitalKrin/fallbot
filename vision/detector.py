from pathlib import Path
from ultralytics import YOLO
import math

KP_CONF_MIN = 0.3  # min confidence for a keypoint to be valid (was 0.5)
L_SHOULDER, R_SHOULDER = 5, 6
L_HIP, R_HIP = 11, 12
L_ANKLE, R_ANKLE = 15, 16
L_KNEE, R_KNEE = 13, 14
LYING_ANGLE = 45  # design choice: halfway between vertical and horizontal
LYING_RATIO = 1.3  # measured: legs-only 0.73, lying around 1.95-2.03
SAME_PERSON_OVERLAP = 0.6  # design choice: the amount of overlap for it to merge boxes
MIN_KPS = 3  # measured: object that would mistakenly identified as human can be 1-2 kps, real person is 4-15 kps
MODEL_PATH = Path(__file__).parent / "yolo26n-pose_ncnn_model"
model = YOLO(str(MODEL_PATH))


def overlap_ratio(box_a, box_b):
    """Returns overlap ratio between two boxes, 1.0 = smaller box fully inside the other box.
       0.0 = there is no overlap and its 2 different people"""
    ax1, ay1, ax2, ay2 = box_a
    bx1, by1, bx2, by2 = box_b
    # Rectangle of the intersection
    ix1 = max(ax1, bx1)
    iy1 = max(ay1, by1)
    ix2 = min(ax2, bx2)
    iy2 = min(ay2, by2)
    # Height and width of the intersection
    iw = max(0, ix2 - ix1)
    ih = max(0, iy2 - iy1)
    # The areas
    inter = iw * ih
    area_a = (ax2 - ax1) * (ay2 - ay1)
    area_b = (bx2 - bx1) * (by2 - by1)
    # intersection divided  by the smaller areas
    return inter / min(area_a, area_b)


def pair_visible(kps_conf, a, b):
    """True if both keypoints a and b are above KP_CONF_MIN"""
    return kps_conf[a] >= KP_CONF_MIN and kps_conf[b] >= KP_CONF_MIN


def segment_angle(kps_xy, a1, a2, b1, b2):
    """Returns angle  from vertical (deg) of the line between midpoint(a1,a2)
       and midpoint(b1,b2). 0=vertical (standing), 90 = horizontal (lying)"""
    # middle point between the first pair
    ax = (kps_xy[a1][0] + kps_xy[a2][0]) / 2
    ay = (kps_xy[a1][1] + kps_xy[a2][1]) / 2

    # middle point between the second pair
    bx = (kps_xy[b1][0] + kps_xy[b2][0]) / 2
    by = (kps_xy[b1][1] + kps_xy[b2][1]) / 2

    # the difference between both middle points in abs
    dx = abs(bx - ax)
    dy = abs(by - ay)

    # Angle in degrees relative to the vertical (y-axis)
    return math.degrees(math.atan2(dx, dy))


def detect_person(frame):
    """frame: 640x480 BGR (picamera2 RGB888 / cv2). Never opens the camera.
    Returns None if nobody, else the best person: a lying one first, then highest conf.
    {"cx", "box": (x1, y1, x2, y2), "lying": bool, "conf", "kps", "seg", "people"}"""
    result = model(frame, verbose=False)[0]
    if result.keypoints is None or result.keypoints.conf is None:
        return None
    kp_conf = result.keypoints.conf.tolist()
    kps_xy = result.keypoints.xy.tolist()
    boxes = result.boxes.xyxy.tolist()
    confs = result.boxes.conf.tolist()
    skip = set()
    for i in range(len(boxes)):
        for j in range(i + 1, len(boxes)):
            if overlap_ratio(boxes[i], boxes[j]) > SAME_PERSON_OVERLAP:
                if confs[i] < confs[j]:
                    skip.add(i)
                else:
                    skip.add(j)
    best = None
    people = 0
    everyone = []  # every person found (for callers that pick by their own rule, e.g. biggest box)
    for i in range(len(kp_conf)):
        if i in skip:
            continue
        kps = sum(c >= KP_CONF_MIN for c in kp_conf[i])
        if kps < MIN_KPS:
            continue
        people += 1
        x1, y1, x2, y2 = boxes[i]
        ratio = (x2 - x1) / (y2 - y1)  # width / height of the box

        shoulders = pair_visible(kp_conf[i], L_SHOULDER, R_SHOULDER)
        hips = pair_visible(kp_conf[i], L_HIP, R_HIP)
        knee = pair_visible(kp_conf[i], L_KNEE, R_KNEE)
        ankle = pair_visible(kp_conf[i], L_ANKLE, R_ANKLE)

        if shoulders and hips:
            angle = segment_angle(kps_xy[i], L_SHOULDER, R_SHOULDER, L_HIP, R_HIP)
            seg = "torso"
        elif hips and knee:
            angle = segment_angle(kps_xy[i], L_HIP, R_HIP, L_KNEE, R_KNEE)
            seg = "thigh"
        elif knee and ankle:
            angle = segment_angle(kps_xy[i], L_KNEE, R_KNEE, L_ANKLE, R_ANKLE)
            seg = "shin"
        else:
            angle = None
            seg = "-"
        if angle is not None:
            posture = "lying" if angle > LYING_ANGLE else "standing"
        else:
            posture = "lying" if ratio > LYING_RATIO else "standing"
        person = {"cx": float((x1 + x2) / 2),
                  "box": (float(x1), float(y1), float(x2), float(y2)),
                  "lying": posture == "lying",
                  "conf": float(confs[i]),
                  "kps": kps,
                  "seg": seg}
        everyone.append(person)
        if best is None:
            best = person
        elif (person["lying"] and not best["lying"]) or (
                person["lying"] == best["lying"] and person["conf"] > best["conf"]):
            best = person
    if best is not None:
        best["people"] = people
        best["all"] = [dict(q) for q in everyone]  # copies, so best does not contain itself
    return best


if __name__ == "__main__":
    import time
    import cv2

    WEBCAM_INDEX = 0  # USB webcam index
    try:
        from picamera2 import Picamera2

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
        time.sleep(2)  # Allow camera to warm up


        def grab():
            # Pi camera gives R,G,B here (seen: blue skin in the video) - OpenCV/YOLO expect B,G,R
            return cv2.cvtColor(cam.capture_array(), cv2.COLOR_RGB2BGR)


        close = cam.stop
        print("using Pi camera")
    except Exception as e:
        print(f"Pi camera not avaliable ({e}) trying to use connected webcam")
        cap = cv2.VideoCapture(WEBCAM_INDEX)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)


        def grab():
            ok, frame = cap.read()
            return frame if ok else None


        close = cap.release
        print("using webcam")

    try:
        while True:
            t = time.perf_counter()
            p = detect_person(grab())
            print(f"{(time.perf_counter() - t) * 1000:.0f} ms {p}")
            time.sleep(0.3)
    finally:
        close()
