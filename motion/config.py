# camera / image 
FRAME_CX = 320 #  image center 
FRAME_W    = 640                 # image width in pixels
CAM_FOV    = 62                  # horizontal field of view in degrees (measured irl)
DEG_PER_PX = CAM_FOV / FRAME_W   # ~0.1 deg per pixel                         

# drive in pulse and in continuous (drive_hybrid.py)
## DICT_4X4_50 4x4 bits the "dictionary" used to generate the markers.
STOP_SIDE =  120 # stop from target
MAX_STEER = 30 #max angle from the the actual source code from the library of picar
KP = 0.08 #deg per pixel
SPEED = 10 # set speed
OBSTACLE_CM = 25 #  ultrasonic stop
PULSE = 0.4 # how long the pulse is in sec
SETTLE = 0.2 # time for the camera head to stop swaying after the robot stops

LOST_PULSE = 3    # misses allowed in pulse mode
LOST_CONT  = 15   # misses allowed in continuous mode
NEAR_SIDE  = 38   # switch pulse to continuous  
FAR_SIDE   = 30   # switch continuous to pulse 
assert FAR_SIDE < NEAR_SIDE < STOP_SIDE, "thresholds out of order" #stop bugs

#  looking around and turning (search.py) 
PAN_ANGLES = [0, -45, 45, -90, 90] #search angel arr
PAN_SETTLE = 0.3 # wait before camera move
SERVO_REVERSED = False   # True if px.set_cam_pan_angle(30) turns the camera LEFT
STEP_T = 0.3                                 # how long to run moter
DEG_PER_PAIR = {"L": 32.0, "R": 26.6}    # servo is un alighned
TURN_TOL = 25                            # if in 25 deg return aligned if not unaligned
MAX_TURN_TRIES = 4
PAUSE = 0.15                        #pause after every drive
HALF_TURN = 180    #  with the +-117 deg scan, two scans cover 360

# patrol (patrol.py)
ROUTE = [0, 1, 2]           # marker ids in visiting order
STATION_PAUSE = 2.0         # wait at each station before the people scan
BACK_OFF_T = 1.0            # reversing away from the marker before turning
OBSTACLE_WAIT = 3.0         # wait before retrying after an obstacle
MAX_OBSTACLE_TRIES = 3      # fail obstacles in a row  = "stuck"
MAX_LAPS = None             # None = patrol forever. a number = stop after that many laps (tests)
MAX_LOST_TRIES = 2
RECOVER_WAIT = 10.0         # sm.py: lost / stuck -> wait this long, then look for any marker again
UNDO_STEP = 3               # way back to the route: undo this many moves, then look for a marker


#  person: when to stop next to the person: ULTRASONIC 
STOP_US_CM = 120           # stop when the ultrasonic reads <= this (design: 1-1.5 m)
US_READS = 5               # checks the median ignores a single spike
CENTER_TOL_PX = 60         # person cx must be within +-this of the image centre (320)
                           
#  person seeing  
LYING_LOOKS = 5            # still frames per "is someone lying there?" check
LYING_VOTES = 3            # of them must say lying
# patrol scan only: how sure we must be before we call something a fallen person (a table was, 31 Dec).
# first guesses! tune them by the "rejected" / "lying=True" lines in the log
LYING_MIN_CONF = 0.5       # YOLO confidence of the box
LYING_MIN_KPS = 5          # visible body points (shoulders, hips, knees...)

#  person approach (pulse-and-look)
LOST_PERSON = 3            # misses in a row give up ("lost")
MAX_PULSES = 40            # safety cap: ~9 cm per pulse -> 3.6 m of driving
CAM_GIVES_RGB = False      # picamera2 "RGB888" is really B,G,R in the array, which is what YOLO wants.
                           # blue wood / blue skin in vision/debug/fall_*.jpg -> flip this
EDGE_PX = 8                # a box this close to the left/right frame edge is cut by it

# wellbeing (sm.py), seconds
ALERT_CALL = False         # False: SMS only, never calls. True: phone call (audio/call.py), no SMS
FAST_TEST = False          # True: the long timers below / 10 (not ANSWER_WAIT), for testing at the desk
ANSWER_WAIT = 10           # wait for "are you ok?" answer
RECHECK_EVERY = 30         # person said ok but still lying: ask again every
GET_UP_LIMIT = 300         # said ok but still down after this -> alert
REALERT_EVERY = 600        # alerted and still lying after this -> alert again
ALERT_RETRY = 15           # the alert did not get through -> try again after this
MAX_ALERTS = 3             # alerts per fall (failed ones do not count)
CLEAR_AFTER = 300          # after an alert, nobody seen for this long -> back to patrol
UP_CHECKS = 2              # checks in a row that must say "up" before the robot leaves
NET_TIMEOUT = 15           # max wait for Google / Twilio, so bad Wi-Fi cannot freeze the robot

if FAST_TEST:
    RECHECK_EVERY /= 10
    GET_UP_LIMIT /= 10
    REALERT_EVERY /= 10
    CLEAR_AFTER /= 10
