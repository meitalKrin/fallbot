"""Speech + alert STUBS - Amit's side. Same functions his real module will provide;
swap the import in wellbeing.py when his code is ready:
    from speech_stub import ask, listen, alert, confirmed_ok
"""


def ask(text):
    print(f"[say] {text}")

def listen(timeout):
    """Stub: real version returns "yes" / "no" / None (silence) within timeout."""
    ans = input(f"[listen {timeout}s] yes/no/<enter>=silence: ").strip().lower()
    if ans in ("yes", "y", "כן"):
        return "yes"
    if ans in ("no", "n", "לא"):
        return "no"
    return None

def alert(reason):
    print(f"[ALERT] {reason}")

def confirmed_ok():
    """Stub: real version = contact pressed 1 / replied to the SMS."""
    return input("[contact] all clear? y/n: ").strip().lower() in ("y", "yes", "כן")
