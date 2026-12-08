"""All knobs of the fallen-person branch, in one place.
Plain numbers you set by trying on the robot - no formulas behind them.
How to find each one is written next to it.
"""

# ---------- when to stop next to the person: ULTRASONIC ----------
# The camera only steers (keeps the person in the middle); the ultrasonic decides
# "close enough". It measures distance directly - no camera tilt, no calibration.
# HOW TO SET: just the distance you want, in cm. Stops too far/close -> change it.
STOP_US_CM = 120           # stop when the ultrasonic reads <= this (design: 1-1.5 m)
US_READS = 5               # readings per check; the median ignores a single spike
CENTER_TOL_PX = 60         # person's cx must be within +-this of the image centre (320),
                           # so the ultrasonic (pointing straight ahead) is aimed at the person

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
