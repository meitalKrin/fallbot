import sounddevice as sd
import speech_recognition as sr

NO_WORDS = {"לא", "כואב", "כואבת", "כאבים", "עזרה", "לעזרה", "הצילו",
            "תעזרו", "תעזור", "תעזרי", "לעזור", "אמבולנס"}
YES_WORDS = {"בסדר", "כן"}

def classify(text):
    words = set(text.replace(",", " ").replace(".", " ").split())
    if words & NO_WORDS:
        return "no"
    if words & YES_WORDS:
        return "yes"
    return None

def record(seconds):
    rate = int(sd.query_devices(kind="input")["default_samplerate"])
    rec = sd.rec(int(seconds * rate), samplerate=rate, channels=1, dtype="int16")
    sd.wait()
    return sr.AudioData(rec.tobytes(), rate, 2)

def listen(timeout):
    try:
        audio = record(timeout)
        text = sr.Recognizer().recognize_google(audio, language="he-IL")
    except Exception as e:
        print("[listen] failed:", repr(e))
        return None
    print("[listen] heard:", text)
    return classify(text) or "unclear"


if __name__ == "__main__":
    assert classify("כן אני בסדר") == "yes"
    assert classify("כן") == "yes"
    assert classify("אני בסדר") == "yes"
    assert classify("אני לא בסדר") == "no"
    assert classify("לא, אני לא בסדר") == "no"
    assert classify("כן כואב לי") == "no"
    assert classify("לא") == "no"
    assert classify("אני צריך עזרה") == "no"
    assert classify("עזרה") == "no"
    assert classify("כן תעזרו לי") == "no"
    assert classify("תקרא לעזרה") == "no"
    assert classify("") is None

    print("דבר עכשיו...")
    print("result:", listen(4))

