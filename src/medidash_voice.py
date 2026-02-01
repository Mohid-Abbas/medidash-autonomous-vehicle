import time
import json
import paho.mqtt.client as mqtt
import speech_recognition as sr
from vosk import Model, KaldiRecognizer

# =========================
# CONFIG
# =========================

MQTT_HOST = "10.175.187.43"
MQTT_PORT = 1883
MQTT_CLIENT_ID = "medidash-voice-controller"

TOPIC_MOVE   = "medidash/cmd/move"
TOPIC_SPEED  = "medidash/cmd/speed"
TOPIC_SERVO  = "medidash/cmd/servo"
TOPIC_AUTO   = "medidash/cmd/auto"
TOPIC_DELIV  = "medidash/cmd/delivery"

SPEED_FORWARD_BACK = 100   # forward/back speed
SPEED_TURN         = 80    # left/right speed

# Select laptop mic device
MIC_DEVICE_INDEX = 4

# ---- Vosk offline model path ----
# Put the path to your extracted Vosk model here, e.g.:
#   C:\\Users\\samra\\Desktop\\vosk-model-small-en-us-0.15
MODEL_PATH = r"C:\Users\samra\Desktop\i243013_i240001_i240071_i240074_i240028_PROJECT\vosk-voice"


# =========================
# MQTT
# =========================

mqtt_client = mqtt.Client(client_id=MQTT_CLIENT_ID)

def mqtt_connect():
    def on_connect(client, userdata, flags, rc):
        if rc == 0:
            print("[MQTT] Connected to broker")
        else:
            print(f"[MQTT] Connection failed with code {rc}")

    mqtt_client.on_connect = on_connect
    mqtt_client.connect(MQTT_HOST, MQTT_PORT, keepalive=60)
    mqtt_client.loop_start()


def send_speed(speed: int):
    speed = max(0, min(255, speed))
    payload = str(speed)
    print(f"[MQTT] speed -> {payload}")
    mqtt_client.publish(TOPIC_SPEED, payload)


def send_move(cmd: str):
    print(f"[MQTT] move -> {cmd}")
    mqtt_client.publish(TOPIC_MOVE, cmd)


def send_delivery_start():
    print("[MQTT] delivery -> start")
    mqtt_client.publish(TOPIC_DELIV, "start")


def send_delivery_cancel():
    print("[MQTT] delivery -> cancel")
    mqtt_client.publish(TOPIC_DELIV, "cancel")


def send_servo_angle(angle: int):
    payload = str(angle)
    print(f"[MQTT] servo -> angle {payload}")
    mqtt_client.publish(TOPIC_SERVO, payload)


def send_brake():
    print("[MQTT] move -> brake")
    mqtt_client.publish(TOPIC_MOVE, "brake")


# =========================
# VOICE COMMAND HANDLER
# =========================

def handle_command(text: str) -> bool:
    """
    Returns True if program should continue,
    False if we should quit.
    """
    t = text.lower().strip()
    print(f"[VOICE] Heard: '{t}'")

    # Exit commands
    if "quit" in t or "exit" in t or "stop program" in t:
        print("[ACTION] Exiting voice controller")
        return False

    # Forward
    if "forward" in t or "go forward" in t or "move forward" in t:
        print("[ACTION] FORWARD @ 100")
        send_speed(SPEED_FORWARD_BACK)
        time.sleep(0.05)
        send_move("forward")
        return True

    # Backward / reverse
    if "backward" in t or "back" in t or "reverse" in t:
        print("[ACTION] BACK @ 100")
        send_speed(SPEED_FORWARD_BACK)
        time.sleep(0.05)
        send_move("back")
        return True

    # Left turn
    if "left" in t and "right" not in t:
        print("[ACTION] LEFT @ 80")
        send_speed(SPEED_TURN)
        time.sleep(0.05)
        send_move("left")
        return True

    # Right turn
    if "right" in t:
        print("[ACTION] RIGHT @ 80")
        send_speed(SPEED_TURN)
        time.sleep(0.05)
        send_move("right")
        return True

    # Stop / brake
    if "stop" in t or "brake" in t or "break" in t:
        print("[ACTION] BRAKE")
        send_brake()
        return True

    # Start delivery / mission
    if "start delivery" in t or "delivery" in t or "start mission" in t:
        print("[ACTION] START DELIVERY")
        send_delivery_start()
        return True

    # Cancel delivery / auto off
    if "cancel delivery" in t or "cancel mission" in t or "stop delivery" in t:
        print("[ACTION] CANCEL DELIVERY")
        send_delivery_cancel()
        return True

    # Open servo (20 degrees)
    if ("open" in t and ("door" in t or "box" in t or "servo" in t)) or "open compartment" in t:
        print("[ACTION] SERVO OPEN (20°)")
        send_servo_angle(20)
        return True

    # Close servo (90 degrees)
    if ("close" in t and ("door" in t or "box" in t or "servo" in t)) or "close compartment" in t:
        print("[ACTION] SERVO CLOSE (90°)")
        send_servo_angle(90)
        return True

    print("[ACTION] No matching command")
    return True


# =========================
# OFFLINE RECOGNITION (VOSK)
# =========================

print("[VOSK] Loading model... (first time may take a few seconds)")
vosk_model = Model(MODEL_PATH)
print("[VOSK] Model loaded.")


def recognize_offline_vosk(recognizer: sr.Recognizer, audio: sr.AudioData) -> str:
    """
    Use Vosk to recognize text from an AudioData object (offline).
    Returns recognized text (lowercase) or empty string if none.
    """
    # Convert the AudioData to 16 kHz, 16-bit mono (as Vosk expects)
    raw = audio.get_raw_data(convert_rate=16000, convert_width=2)

    rec = KaldiRecognizer(vosk_model, 16000)
    rec.AcceptWaveform(raw)
    result_json = rec.FinalResult()

    try:
        result = json.loads(result_json)
    except json.JSONDecodeError:
        return ""

    text = result.get("text", "")
    return text.strip()


# =========================
# MAIN LOOP
# =========================

def main():
    mqtt_connect()

    recognizer = sr.Recognizer()

    # List of all sound devices
    print("\n=== Available microphones ===")
    mic_names = sr.Microphone.list_microphone_names()
    for i, name in enumerate(mic_names):
        print(f"{i}: {name}")
    if MIC_DEVICE_INDEX is None:
        print("MIC_DEVICE_INDEX = None -> using default system microphone.")
    else:
        if 0 <= MIC_DEVICE_INDEX < len(mic_names):
            print(f"Using device_index={MIC_DEVICE_INDEX}: {mic_names[MIC_DEVICE_INDEX]}")
        else:
            print(f"WARNING: MIC_DEVICE_INDEX {MIC_DEVICE_INDEX} out of range, using default mic.")
            globals()["MIC_DEVICE_INDEX"] = None  # fall back to default

    # Create microphone object
    try:
        # You can force sample_rate=16000 to match Vosk
        mic = sr.Microphone(device_index=MIC_DEVICE_INDEX, sample_rate=16000)
        print("[AUDIO] Microphone opened successfully.")
    except OSError as e:
        print(f"[AUDIO] Error opening microphone: {e}")
        print("Check if your mic is connected or change MIC_DEVICE_INDEX.")
        return

    # Adjust once for ambient noise
    with mic as source:
        print("\nCalibrating microphone for ambient noise... (2 seconds)")
        recognizer.adjust_for_ambient_noise(source, duration=2)
        print(f"[AUDIO] Minimum energy threshold set to {recognizer.energy_threshold}\n")

    print("=== MediDash Voice Controller (OFFLINE: Vosk) ===")
    print("Say commands like: forward, back, left, right, stop, start delivery, open door, close door")
    print("Say 'quit' or 'exit' to stop this script.\n")

    running = True
    while running:
        try:
            with mic as source:
                print("Listening... (speak now)")
                audio = recognizer.listen(source, phrase_time_limit=4)
                print("[AUDIO] Got audio, recognizing offline with Vosk...")

            try:
                text = recognize_offline_vosk(recognizer, audio)
                if text:
                    print(f"[VOSK] Recognized (offline): {text}")
                    running = handle_command(text)
                else:
                    print("[VOICE] No text recognized (offline)")
            except Exception as e:
                print(f"[VOICE] Offline recognition error: {e}")

        except KeyboardInterrupt:
            print("\n[MAIN] KeyboardInterrupt, exiting...")
            running = False

    mqtt_client.loop_stop()
    mqtt_client.disconnect()
    print("[MAIN] MQTT disconnected. Bye!")


if __name__ == "__main__":
    main()
