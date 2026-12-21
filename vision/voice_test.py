import os
import time
import logging
from twilio.rest import Client
from twilio.base.exceptions import TwilioRestException
from dotenv import load_dotenv
load_dotenv()

logging.basicConfig(level=logging.INFO)  # מדפיס את בקשות ה-HTTP ש-Twilio שולח

SID   = os.environ["TWILIO_SID"]
TOKEN = os.environ["TWILIO_TOKEN"]
FROM  = os.environ["TWILIO_FROM"]
TO    = os.environ["TWILIO_TO"]

client = Client(SID, TOKEN)

try:
    call = client.calls.create(
        to=TO,
        from_=FROM,
        url="https://twimlets.com/message?Message%5B0%5D=https%3A%2F%2Fmeitalkrin.github.io%2Ffallbot%2Faudio%2Falert_moti.mp3",
    )

except TwilioRestException as e:
    # שגיאות כמו 21215 (Geo) / 21219 (לא מאומת) / 21211 (פורמט) נופלות כאן מיד
    print("REJECTED:", e.code, e.msg)  # <-- breakpoint כאן
    raise

print("Created:", call.sid)

# אם Twilio קיבל את הבקשה, עוקבים אחרי הסטטוס עד שהשיחה מסתיימת
while True:
    c = client.calls(call.sid).fetch()
    print("status:", c.status)  # <-- breakpoint כאן
    if c.status in ("completed", "failed", "busy", "no-answer", "canceled"):
        break
    time.sleep(2)