#import time
from config import ANSWER_WAIT, RECHECK_EVERY, GET_UP_LIMIT, REASSURE_EVERY
from speech_stub import ask, listen, alert, confirmed_ok   # later: Amit's module


def stay_until_all_clear():
    while True:
        if confirmed_ok():
            ask("Help has arrived. Going back to patrol.")
            return
        ask("Help is on the way. I am staying with you.")
        time.sleep(REASSURE_EVERY)


def wellbeing_check(still_lying):
    ask("Hello, I saw that you fell. Are you okay?")
    ans = listen(ANSWER_WAIT)
    if ans != "yes":                                   # "no" or silence
        alert("no answer" if ans is None else "said not ok")
        stay_until_all_clear()
        return "alerted"

    t0 = time.monotonic()
    while True:
        time.sleep(RECHECK_EVERY)
        if not still_lying():
            ask("Good that you are up. Going back to patrol.")
            return "ok"
        if time.monotonic() - t0 >= GET_UP_LIMIT:
            alert(f"still on the floor after {GET_UP_LIMIT:.0f}s")
            stay_until_all_clear()
            return "alerted"
        ask("Are you still okay?")
        ans = listen(ANSWER_WAIT)
        if ans != "yes":
            alert("no answer on recheck" if ans is None else "said not ok on recheck")
            stay_until_all_clear()
            return "alerted"
