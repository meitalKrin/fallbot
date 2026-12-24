
import os
from dotenv import load_dotenv
from twilio.rest import Client
from urllib.parse import quote
load_dotenv()
BASE = "https://meitalkrin.github.io/fallbot/audio/"

def alert(reason):
    name = "alert_moti.mp3"
    # אם reason מתחיל ב-"no answer", להחליף ל-"no_answer_moti.mp3"
    if reason.startswith("no answer"):
        name = "no_answer_moti.mp3"
    try:
        client = Client(os.environ["TWILIO_SID"], os.environ["TWILIO_TOKEN"])
        call = client.calls.create(
            to=os.environ["TWILIO_TO"], from_=os.environ["TWILIO_FROM"],
            url="https://twimlets.com/message?Message%5B0%5D=" + quote(BASE + name, safe=""))
        print("[ALERT]", reason, call.sid)
    except Exception as e:
        print("[ALERT] call failed:", repr(e))

if __name__ == "__main__":
    alert("no answer")