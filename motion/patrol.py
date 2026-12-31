import time
from drive_hybrid import approach, px, cam   # the import runs the hardware init once
from search import search_360, scan_for_any
from person import scan_for_person
from move_log import undo_moves
from config import (SPEED, ROUTE, STATION_PAUSE, BACK_OFF_T, OBSTACLE_WAIT, MAX_OBSTACLE_TRIES,
                    MAX_LAPS, MAX_LOST_TRIES, UNDO_STEP)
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


# look around (no driving) for any marker of the route. returns its index in ROUTE or None
# order: the next station i, the one before it, then the rest
def find_route_marker(i):
    order = [i, (i - 1) % len(ROUTE)]
    order += [k for k in range(len(ROUTE)) if k not in order]
    marker = scan_for_any([ROUTE[k] for k in order])
    if marker is None:
        return None
    return next(k for k in order if ROUTE[k] == marker)


# from the fallen person back to the route: undo a few moves, look for a marker, repeat.
# the first marker we see tells us where we are, so the error of the blind moves does not pile up.
# returns the index in ROUTE to drive to
def return_to_route(log, i):
    while True:
        undo_moves(log, UNDO_STEP)
        found = find_route_marker(i)
        if found is not None:
            print(f"[return] marker {ROUTE[found]} seen, {len(log)} moves not needed")
            log.clear()
            return found
        if not log:                 # everything undone: (roughly) where the branch started
            print("[return] no marker seen, patrol will search")
            back_off()
            return i


# returns (result, bearing, i, laps) - i/laps let the FSM resume from the same place
def patrol(i=0, laps=0):
    obstacle_tries = 0
    lost_tries = 0
    while MAX_LAPS is None or laps < MAX_LAPS:
        target = ROUTE[i]
        print(f"[patrol] -> marker {target}")

        turn = search_360(target)          # face the marker before driving
        # (no people check after the 180 turn for now: turn_in_place moves the robot
        #  after it, so that bearing would already be wrong)
        if turn != "aligned":
            print(f"[patrol] could not face marker {target} ({turn})")
            return "lost", None, i, laps

        result = approach(target)          # "arrived" / "lost" / "obstacle"

        if result == "arrived":
            obstacle_tries = 0
            lost_tries = 0
            time.sleep(STATION_PAUSE)

            # people scan at the station: robot is still, facing the station marker
            bearing = people_check(f"at station {target}")

            i = (i + 1) % len(ROUTE)       # next station (wraps 2 -> 0)
            if i == 0:
                laps += 1
            if bearing is not None:
                return "person", bearing, i, laps
            back_off()

        elif result == "obstacle":
            obstacle_tries += 1
            print(f"[patrol] obstacle (try {obstacle_tries})")
            # the obstacle can BE the fallen person: make room (too close = the camera sees
            # only a part of the body) and look, before we wait or give up
            back_off()
            bearing = people_check(f"in the way to marker {target}")
            if bearing is not None:
                return "person", bearing, i, laps      # i unchanged -> same marker afterwards
            if obstacle_tries >= MAX_OBSTACLE_TRIES:
                print(f"[patrol] blocked {obstacle_tries} times at marker {target}")
                return "stuck", None, i, laps
            time.sleep(OBSTACLE_WAIT)      # i unchanged -> retry the same marker

        else:  # "lost"
            lost_tries += 1
            if lost_tries >= MAX_LOST_TRIES:
                print(f"[patrol] lost marker {target} {lost_tries} times")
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
