"""All knobs of the fallen-person branch, in one place.
Plain numbers you set by trying on the robot - no formulas behind them.
How to find each one is written next to it.
"""

# ---------- when to stop next to the person ----------
# y2 = bottom edge of the person's box in the image (px, grows DOWN, 0..479).
# The closer the robot, the lower the box -> the bigger y2.
# HOW TO SET: robot still, target on the floor where you want the robot to stop
# (e.g. 120 cm from the lens), run `python3 vision_stub.py`, read box[3] -> put it here.
# Stops too far -> raise it. Stops too close -> lower it.
STOP_Y2 = 334              # 8 Dec, marker 9: 337 at 100 cm, 324 at 200 cm

# ---------- seeing ----------
LYING_LOOKS = 5            # still frames per "is someone lying there?" check
LYING_VOTES = 3            # of them must say lying

# ---------- approach (pulse-and-look) ----------
LOST_PERSON = 3            # misses in a row -> give up ("lost")
MAX_PULSES = 25            # safety cap: ~9 cm per pulse -> ~2.3 m max

# ---------- wellbeing timers (s) ----------
FAST_TEST = True           # True: every timer below / 10, for testing at the desk
ANSWER_WAIT = 10           # wait for "are you ok?" answer
RECHECK_EVERY = 30         # person said ok but still lying: ask again every
GET_UP_LIMIT = 300         # said ok but still down after this -> alert
REASSURE_EVERY = 60        # after an alert: "help is coming" every

if FAST_TEST:
    RECHECK_EVERY /= 10
    GET_UP_LIMIT /= 10
    REASSURE_EVERY /= 10
