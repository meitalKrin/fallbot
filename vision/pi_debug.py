import time
import cv2
from pathlib import Path
from detector import detect_person

DEBUG_DIR = Path(__file__).parent / "debug"
VIDEO_FPS = 10
FRAME_SIZE = (640, 480)
WEBCAM_INDEX = 0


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



DEBUG_DIR.mkdir(exist_ok=True)
stamp = time.strftime("%Y%m%d_%H%M%S")
fourcc = cv2.VideoWriter_fourcc(*"mp4v")
raw_out = cv2.VideoWriter(str(DEBUG_DIR / f"raw_{stamp}.mp4"), fourcc, VIDEO_FPS, FRAME_SIZE)
ann_out = cv2.VideoWriter(str(DEBUG_DIR / f"annotated_{stamp}.mp4"), fourcc, VIDEO_FPS, FRAME_SIZE)
print(f"recording to {DEBUG_DIR} - Ctrl+C to stop")

was_lying = None

try:
    while True:
        frame = grab()
        if frame is None:
            continue
        t = time.perf_counter()
        p = detect_person(frame)
        ms = (time.perf_counter() - t) * 1000
        raw_out.write(frame)
        ann = frame.copy()
        if p is not None:
            x1, y1, x2, y2 = [int(v) for v in p["box"]]
            color = (0, 0, 255) if p["lying"] else (0, 255, 0)  # BGR: red if lying, green if not
            cv2.rectangle(ann, (x1, y1), (x2, y2), color, 3)
            text = f"lying={p['lying']} conf={p['conf']:.2f} kps={p['kps']} seg={p['seg']} people={p['people']}"
            cv2.putText(ann, text, (x1 + 5, y1 + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        cv2.putText(ann, f"{ms:.0f} ms", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        ann_out.write(ann)
        lying = p is not None and p["lying"]
        if lying != was_lying:
            name = f"{stamp}_{time.time():.1f}_{'lying' if lying else 'no'}.jpg"
            cv2.imwrite(str(DEBUG_DIR / name), ann)
            print(f"{ms:.0f} ms -> {'LYING' if lying else 'no one lying'} ({name})")
            was_lying = lying
finally:
    raw_out.release()
    ann_out.release()
    close()
    print("saved")


