## בדיקות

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
