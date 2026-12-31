"""What sm.py uses to talk: ask (speaker), listen (microphone), alert (SMS, or Amit's phone call).
The recordings, audio/speech.py and audio/call.py are Amit's and are used as they are.

python3 voice.py number  -> only prints who gets the alerts, sends nothing
python3 voice.py sms     -> sends one real SMS
sudo python3 voice.py    -> speaker + microphone test, sends nothing"""
import os
import subprocess
import sys
import tempfile
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))                 # repo root, so audio/ is importable from motion/

from dotenv import load_dotenv
from twilio.http.http_client import TwilioHttpClient
from twilio.rest import Client
from audio import call, speech                # Amit's
from config import ALERT_CALL, NET_TIMEOUT

# secrets are only in .env (git ignores it). both places that were used so far
load_dotenv(ROOT / ".env")
load_dotenv(ROOT / "vision" / ".env")

NEEDED = ("TWILIO_SID", "TWILIO_TOKEN", "TWILIO_FROM", "TWILIO_TO")
missing = [name for name in NEEDED if not os.environ.get(name)]
if missing:       # better to stop here than to find out when someone is on the floor
    raise SystemExit(f"[voice] missing in .env: {', '.join(missing)}")

TARGET = "..." + os.environ["TWILIO_TO"][-4:]                       # last 4 digits, safe to paste in a chat
print(f"[voice] alerts go to {TARGET} by {'phone call' if ALERT_CALL else 'SMS only'}")

CLIPS = {"ask": "ask_moti.mp3", "unclear": "unclear_moti.mp3"}      # in audio/
SMS_TEXT = "fallbot: ייתכן שמישהו נפל בבית וצריך עזרה. נא לבדוק מיד."


## runs fn in a thread and stops waiting after `seconds`: Google and Twilio have no time limit of
## their own, so bad Wi-Fi could freeze the robot. returns (finished?, result)
def with_limit(seconds, fn, *args):
    result = []
    t = threading.Thread(target=lambda: result.append(fn(*args)), daemon=True)
    t.start()
    t.join(seconds)
    return (True, result[0]) if result else (False, None)


## play_audio from demo/demo_fall.py (tested on the robot). copied and not imported, because importing
## the demo also starts its video recording. needs sudo, the speaker is off without it
def play(mp3):
    try:
        wav = Path(tempfile.gettempdir()) / f"fallbot_{mp3.stem}.wav"
        if not wav.exists():
            subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(mp3), str(wav)], check=True)
        from robot_hat.device import enable_speaker
        enable_speaker()
        subprocess.run(["aplay", "-q", str(wav)], check=True, timeout=60)
    except Exception as e:
        print(f"[voice] could not play {mp3.name}: {e!r}")


def ask(text, clip="ask"):
    print(f"[say] {text}")
    play(ROOT / "audio" / CLIPS[clip])


## Amit's listen: "yes" / "no" / "unclear" / None (silence, or no internet)
def listen(timeout):
    finished, ans = with_limit(timeout + NET_TIMEOUT, speech.listen, timeout)
    if not finished:
        print("[listen] no result in time")
    return ans


## returns True if Twilio accepted the SMS (accepted is not yet delivered)
def send_sms(reason):
    try:
        client = Client(os.environ["TWILIO_SID"], os.environ["TWILIO_TOKEN"],
                        http_client=TwilioHttpClient(timeout=NET_TIMEOUT))
        sms = client.messages.create(to=os.environ["TWILIO_TO"], from_=os.environ["TWILIO_FROM"], body=SMS_TEXT)
        print(f"[ALERT] {reason}: SMS to {TARGET}, {sms.sid}")
        return True
    except Exception as e:
        print(f"[ALERT] SMS failed: {e!r}")
        return False


## returns False if it did not get through -> sm.py tries again
def alert(reason):
    if not ALERT_CALL:
        return send_sms(reason)               # never calls
    # Amit's alert only prints an error, it does not return it. so here False = no reply in time
    finished, _ = with_limit(NET_TIMEOUT, call.alert, reason)
    return finished


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else ""
    if what == "sms":
        send_sms("test")
    elif what != "number":
        ask("Are you okay?")
        print("answer:", listen(5))
