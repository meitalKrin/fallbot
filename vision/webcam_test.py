import sys
import cv2
import math
from ultralytics import YOLO
from collections import deque
MODEL_PATH = "yolo26n-pose_ncnn_model"  # NCNN export, imgsz 640 - fast on ARM (Pi)
FRAME_WIDTH, FRAME_HEIGHT = 640, 480 #same as robot camera
CAMERA_INDEX = 0
KP_CONF_MIN = 0.3 # min confidence for a keypoint to be, valid was 0.5
#from COCO keypoint order
L_SHOULDER, R_SHOULDER = 5,6
L_HIP, R_HIP = 11,12 
L_ANKLE, R_ANKLE = 15,16
L_KNEE, R_KNEE = 13,14
LYING_ANGLE = 45 #design choice: halfway between vertical and horizontal
LYING_RATIO = 1.3 #measured: legs-only 0.73, lying around 1.95-2.03
SAME_PERSON_OVERLAP = 0.6 #design choice: the amount of overlap for it to merge boxes
PRINT_EVERY = 30 #design choice: every 30 frames print
SHOW = True #False on the robot without screen and drawing cost time

LYING_WINDOW = 15 #design choice: frames to look back
LYING_VOTES = 10 #design choice: how many of them must be "lying"


def overlap_ratio(box_a, box_b):
    """Returns overlap ratio between two boxes, 1.0 = smaller box fully inside the other box.
       0.0 = there is no overlap and its 2 different people"""
    ax1, ay1, ax2, ay2 = box_a
    bx1, by1, bx2, by2 = box_b
    #Rectangle of the intersection
    ix1 = max(ax1, bx1)
    iy1 = max(ay1, by1)
    ix2 = min(ax2, bx2)
    iy2 = min(ay2, by2)
    #Height and width of the intersection
    iw = max(0, ix2 - ix1)
    ih = max(0,iy2 - iy1)
    #The Surfaces
    inter = iw * ih
    area_a = (ax2 - ax1) * (ay2 - ay1)
    area_b = (bx2 - bx1) * (by2 - by1)
    #cutting divided  by the smaller areas
    return inter / min(area_a, area_b)



def pair_visible(kps_conf, a, b):
    """True if both keypoints a and b are above KP_CONF_MIN"""
    return kps_conf[a] >= KP_CONF_MIN and kps_conf[b] >= KP_CONF_MIN

def segment_angle(kps_xy, a1, a2, b1, b2):
    """Returns angle  from vertical (deg) of the line between midpoint(a1,a2)
       and midpoint(b1,b2). 0=vertical (standing), 90 = horizontal (lying)"""
    # middle point between the first pair
    ax = (kps_xy[a1][0] + kps_xy[a2][0])/2
    ay = (kps_xy[a1][1] + kps_xy[a2][1])/2

    # middle point between the second pair
    bx = (kps_xy[b1][0] + kps_xy[b2][0])/2
    by = (kps_xy[b1][1] + kps_xy[b2][1])/2

    #the difference between both middle points in abs
    dx = abs(bx - ax)
    dy = abs(by - ay)

    #Angle in degrees relative to the vertical (y-axis)
    return math.degrees(math.atan2(dx,dy))



assert overlap_ratio((0, 0, 100, 100), (20, 20, 40, 40)) == 1.0    # hand inside body
assert overlap_ratio((0, 0, 10, 10), (50, 50, 60, 60)) == 0.0      # far apart
assert overlap_ratio((0, 0, 10, 10), (5, 0, 15, 10)) == 0.5        # half overlap

model = YOLO(MODEL_PATH)
print("model loaded")
cap = cv2.VideoCapture(CAMERA_INDEX)
if not cap.isOpened(): #in case it doesnt detect any camera
    print("can't open camera")
    sys.exit(1)

#for testing with a different camera but with the camera's width and height
cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)

#rotation when pausing to make sure the object is indeed a human lying on the floor
ROTATIONS = [None, cv2.ROTATE_90_CLOCKWISE, cv2.ROTATE_90_COUNTERCLOCKWISE]
ROTATION_NAMES = ["0","90","270"]
rot_idx = 0

frame_count = 0
was_lying = False
history = deque(maxlen=LYING_WINDOW) #last N frames lying yes/no

while True:
    ok,frame = cap.read()
    if not ok: #if a frame didnt arrive
        print("can't read camera")
        break
    if frame.shape != (FRAME_HEIGHT, FRAME_WIDTH, 3):  # for testing if the camera brings a different shape
        print(f"Wrong frame shape: {frame.shape}")
    if ROTATIONS[rot_idx] is not None:
        frame = cv2.rotate(frame, ROTATIONS[rot_idx])
    lying_now = False

    result = model(frame,verbose=False)[0]

    frame_count += 1
    if frame_count % PRINT_EVERY == 0:
        print (f" {result.speed}, camera rotation: {rot_idx}")

    if SHOW:
        frame_out = result.plot()
    if result.keypoints is not None and result.keypoints.conf is not None: #if person detected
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
        for i in range(len(kp_conf)):
            if i in skip:
                continue
            good_kps = sum(c >= KP_CONF_MIN for c in kp_conf[i])
            x1, y1, x2 , y2 = boxes[i]
            ratio = (x2-x1) / (y2-y1) # width / height of the box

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
            if SHOW:
                if posture == "lying":
                    cv2.rectangle(frame_out, (int(x1), int(y1)), (int(x2), int(y2)), (0, 0, 255), 3)
                color = (0, 0, 255) if posture == "lying" else (0, 255, 0)
            if posture == "lying": #print for pi terminal
                lying_now = True





            angle_txt = f"{angle:.0f}" if angle is not None else "-"

            line1 = f"kps {good_kps}/17 ratio {ratio:.2f} angle {angle_txt} ({seg}) | {posture}"
            #line2 = f"sh {shoulders:d} | hip {hips:d} | ankle {ankle:d} | knee {knee:d}"
            if SHOW:
                cv2.putText(frame_out,line1, (int(x1)+10, int(y1)+40),
                            cv2.FONT_HERSHEY_SIMPLEX,0.6, (color), 2)
                #cv2.putText(frame_out,line2, (int(x1), int(y2) - 10),
                            #cv2.FONT_HERSHEY_SIMPLEX,0.6, (color), 2)
    history.append(lying_now)
    stable_lying = sum(history) >= LYING_VOTES
    if stable_lying and not was_lying:
        print("lying detected")
    elif not stable_lying and was_lying:
        print("no one lying")
    was_lying = stable_lying

    if SHOW:
        cv2.putText(frame_out, f"rot {ROTATION_NAMES[rot_idx]}", (10,30),
                    cv2.FONT_HERSHEY_COMPLEX,0.6, (0,255,0), 2)
        cv2.imshow("webcam_test", frame_out)
        key = cv2.waitKey(1) &0xFF
        if key == ord('q'):
            break
        if key == ord('r'):
            rot_idx = (rot_idx + 1) % len(ROTATIONS)

cap.release()
if SHOW:
    cv2.destroyAllWindows()







