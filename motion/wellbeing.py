"""Wellbeing check - the decision flow after the robot reached a fallen person.
Robot logic (mine): WHEN to ask, wait, recheck, alert. The tools (ask/listen/alert) are Amit's.
Later this becomes the CHECK / ALERT states of main.py.
"""
import time
from config import ANSWER_WAIT, RECHECK_EVERY, GET_UP_LIMIT, REASSURE_EVERY
from speech_stub import ask, listen, alert, confirmed_ok   # later: Amit's module


def stay_until_all_clear():
    """After an alert: stay, reassure every REASSURE_EVERY s, leave only on explicit confirmation."""
    while True:
        if confirmed_ok():
            ask("עזרה הגיעה. אני חוזר לסיור.")
            return
        ask("עזרה בדרך, אני נשאר איתך.")
        time.sleep(REASSURE_EVERY)


def wellbeing_check(still_lying):
    """Decision flow. Returns "ok" (person got up) or "alerted" (help confirmed).
    still_lying: a function () -> bool, passed in by the caller (person.py gives
    confirm_lying-based one). Passing it in keeps this file free of camera code -
    like a function pointer argument in C.
    Uses time.monotonic(): it never jumps if the system clock is changed (NTP sync on the Pi)."""
    ask("שלום, ראיתי שנפלת. אתה בסדר?")
    ans = listen(ANSWER_WAIT)
    if ans != "yes":                                   # "no" or silence
        alert("no answer" if ans is None else "said not ok")
        stay_until_all_clear()
        return "alerted"

    t0 = time.monotonic()
    while True:
        time.sleep(RECHECK_EVERY)
        if not still_lying():
            ask("טוב שקמת. אני חוזר לסיור.")
            return "ok"
        if time.monotonic() - t0 >= GET_UP_LIMIT:
            alert(f"still on the floor after {GET_UP_LIMIT:.0f}s")
            stay_until_all_clear()
            return "alerted"
        ask("אתה עדיין בסדר?")
        ans = listen(ANSWER_WAIT)
        if ans != "yes":
            alert("no answer on recheck" if ans is None else "said not ok on recheck")
            stay_until_all_clear()
            return "alerted"
