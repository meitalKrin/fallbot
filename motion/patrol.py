import time
from drive_hybrid import approach, px, cam   # the import runs the hardware init once
from search import search_360
from person import scan_for_person
from config import (SPEED, ROUTE, STATION_PAUSE, BACK_OFF_T, OBSTACLE_WAIT, MAX_OBSTACLE_TRIES,
                    MAX_LAPS, MAX_LOST_TRIES)
# move back to increse view spread
def back_off():
    px.set_dir_servo_angle(0)   # straight wheels so we reverse in a line
    px.backward(SPEED)
    time.sleep(BACK_OFF_T)
    px.stop()

#check for a person in every marker
def people_check(where):
    bearing = scan_for_person()
    if bearing is not None:
        print(f"[patrol] lying person {where}, bearing {bearing:+.0f} deg")
    return bearing          # the FSM decides what to do with it


# returns (result, bearing, i, laps) - i/laps let the FSM resume from the same place
def patrol(i=0, laps=0, resume=False):
    if resume:
        back_off()                 # after the person branch we are back at the station
    obstacle_tries = 0
    lost_tries = 0
    while laps < MAX_LAPS:
        target = ROUTE[i]
        print(f"[patrol] -> marker {target}")

        turn = search_360(target)          # face the marker before driving
        # (no people check after the 180 turn for now: turn_in_place moves the robot
        #  after it, so that bearing would already be wrong)
        if turn != "aligned":
            print(f"[patrol] could not face marker {target} ({turn}) - stopping")
            return "lost", None, i, laps

        result = approach(target)          # "arrived" / "lost" / "obstacle"

        if result == "arrived":
            obstacle_tries = 0
            lost_tries = 0
            time.sleep(STATION_PAUSE)

            # people scan at the station: robot is still, facing the station marker.
            # undo brings us back (roughly) here; back_off + search_360 re-anchor us
            bearing = people_check(f"at station {target}")

            i = (i + 1) % len(ROUTE)       # next station (wraps 2 -> 0)
            if i == 0:
                laps += 1
            if bearing is not None:
                return "person", bearing, i, laps   # resume=True will do the back_off
            back_off()

        elif result == "obstacle":
            obstacle_tries += 1
            if obstacle_tries >= MAX_OBSTACLE_TRIES:
                print(f"[patrol] blocked {obstacle_tries} times at marker {target} - giving up")
                return "stuck", None, i, laps
            print(f"[patrol] obstacle, waiting {OBSTACLE_WAIT}s (try {obstacle_tries})")
            time.sleep(OBSTACLE_WAIT)      # i unchanged -> retry the same marker

        else:  # "lost"
            lost_tries += 1
            if lost_tries >= MAX_LOST_TRIES:
                print(f"[patrol] lost marker {target} {lost_tries} times - giving up")
                return "lost", None, i, laps
            print(f"[patrol] lost marker {target} - backing off, then searching (try {lost_tries})")
            back_off()   # usually lost because we got too close / too much to the side:
                         # make room so the marker fits in the frame again for search_360
            # i unchanged -> loop top runs search_360 and retries the same marker

    return "done", None, i, laps


if __name__ == "__main__":
    try:
        print("patrol result:", patrol())
    finally:
        px.stop()
        px.set_dir_servo_angle(0)
        cam.stop()