import tkinter as tk
from tkinter import ttk
import json
import time
import threading

import paho.mqtt.client as mqtt

# =========================
# MQTT CONFIG
# =========================

MQTT_HOST = "10.175.187.43"   # same as ESP32
MQTT_PORT = 1883
MQTT_CLIENT_ID = "medidash-gui-controller"

TOPIC_MOVE   = "medidash/cmd/move"
TOPIC_SPEED  = "medidash/cmd/speed"
TOPIC_SERVO  = "medidash/cmd/servo"
TOPIC_AUTO   = "medidash/cmd/auto"
TOPIC_DELIV  = "medidash/cmd/delivery"
TOPIC_TELE   = "medidash/telemetry"

# Defaults
DEFAULT_SPEED_FORWARD_BACK = 100
DEFAULT_SPEED_TURN = 80


# =========================
# MQTT CLIENT
# =========================

# For paho-mqtt v2.0+
mqtt_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1,
                          client_id=MQTT_CLIENT_ID)

# Will be set later from GUI init
_gui_update_queue = []  # simple list used as queue
_gui_lock = threading.Lock()


def enqueue_gui_update(func, *args, **kwargs):
    """Thread-safe: queue a GUI update (called from MQTT thread)."""
    with _gui_lock:
        _gui_update_queue.append((func, args, kwargs))


def mqtt_on_connect(client, userdata, flags, rc):
    if rc == 0:
        print("[MQTT] Connected to broker")
        client.subscribe(TOPIC_TELE)
    else:
        print(f"[MQTT] Connection failed with code {rc}")


def mqtt_on_message(client, userdata, msg):
    # We only subscribed to telemetry topic
    if msg.topic == TOPIC_TELE:
        payload = msg.payload.decode("utf-8", errors="ignore")
        # print("[MQTT] Telemetry:", payload)
        try:
            data = json.loads(payload)
        except json.JSONDecodeError:
            return

        # Extract some nice fields
        state = data.get("state", "UNK")
        dist = data.get("distance_cm", None)
        nav = data.get("nav", "UNK")

        # queue GUI update (thread-safe)
        enqueue_gui_update(update_status_labels_from_mqtt, state, dist, nav)


def mqtt_connect():
    mqtt_client.on_connect = mqtt_on_connect
    mqtt_client.on_message = mqtt_on_message
    mqtt_client.connect(MQTT_HOST, MQTT_PORT, keepalive=60)
    mqtt_client.loop_start()


def mqtt_publish(topic: str, payload: str):
    print(f"[MQTT] {topic} -> {payload}")
    mqtt_client.publish(topic, payload)


# =========================
# GUI LOGIC HELPERS
# =========================

def send_speed(val: int):
    val = max(0, min(255, int(val)))
    mqtt_publish(TOPIC_SPEED, str(val))


def send_move(cmd: str):
    mqtt_publish(TOPIC_MOVE, cmd)


def send_auto(on: bool):
    mqtt_publish(TOPIC_AUTO, "on" if on else "off")


def send_delivery_start():
    mqtt_publish(TOPIC_DELIV, "start")


def send_delivery_cancel():
    mqtt_publish(TOPIC_DELIV, "cancel")


def send_servo_angle(angle: int):
    mqtt_publish(TOPIC_SERVO, str(angle))


# =========================
# GUI UPDATE FROM MQTT
# =========================

def update_status_labels_from_mqtt(state: str, distance_cm, nav: str):
    # This function will be called in the main Tk thread via root.after
    if distance_cm is None:
        dist_str = "--.-"
    else:
        dist_str = f"{distance_cm:.1f}"

    state_var.set(state)
    dist_var.set(dist_str)
    nav_var.set(nav)


def process_gui_queue():
    # Called periodically via root.after to handle queued MQTT updates
    with _gui_lock:
        items = list(_gui_update_queue)
        _gui_update_queue.clear()

    for func, args, kwargs in items:
        try:
            func(*args, **kwargs)
        except Exception as e:
            print("[GUI] Error applying update:", e)

    root.after(100, process_gui_queue)  # schedule next check


# =========================
# TKINTER GUI SETUP
# =========================

root = tk.Tk()
root.title("MediDash MQTT Controller")
root.geometry("430x420")

main_frame = ttk.Frame(root, padding=10)
main_frame.pack(fill="both", expand=True)

# ---- Status / Telemetry ----
state_var = tk.StringVar(value="IDLE")
dist_var  = tk.StringVar(value="--.-")
nav_var   = tk.StringVar(value="IDLE")

status_frame = ttk.LabelFrame(main_frame, text="Robot Status")
status_frame.grid(row=0, column=0, columnspan=3, sticky="ew", pady=(0,10))

ttk.Label(status_frame, text="State:").grid(row=0, column=0, sticky="w")
ttk.Label(status_frame, textvariable=state_var, width=10).grid(row=0, column=1, sticky="w")

ttk.Label(status_frame, text="Distance:").grid(row=1, column=0, sticky="w")
ttk.Label(status_frame, textvariable=dist_var, width=10).grid(row=1, column=1, sticky="w")
ttk.Label(status_frame, text="cm").grid(row=1, column=2, sticky="w")

ttk.Label(status_frame, text="Nav:").grid(row=0, column=2, sticky="e")
ttk.Label(status_frame, textvariable=nav_var, width=10).grid(row=0, column=3, sticky="w")

# ---- Speed Slider ----
speed_frame = ttk.LabelFrame(main_frame, text="Speed")
speed_frame.grid(row=1, column=0, columnspan=3, sticky="ew", pady=(0,10))

speed_var = tk.IntVar(value=DEFAULT_SPEED_FORWARD_BACK)

def on_speed_change(event=None):
    val = speed_var.get()
    speed_label_var.set(str(val))
    send_speed(val)

speed_label_var = tk.StringVar(value=str(DEFAULT_SPEED_FORWARD_BACK))

speed_scale = ttk.Scale(speed_frame, from_=0, to=255, orient="horizontal",
                        variable=speed_var, command=lambda v: on_speed_change())
speed_scale.grid(row=0, column=0, columnspan=2, sticky="ew", padx=5, pady=5)

ttk.Label(speed_frame, text="Speed:").grid(row=0, column=2, sticky="e")
ttk.Label(speed_frame, textvariable=speed_label_var, width=4).grid(row=0, column=3, sticky="w")

speed_frame.columnconfigure(0, weight=1)


# ---- Movement Buttons (D-pad style) ----
move_frame = ttk.LabelFrame(main_frame, text="Manual Control")
move_frame.grid(row=2, column=0, columnspan=3, pady=(0,10))

def move_forward():
    send_speed(speed_var.get())
    send_move("forward")

def move_back():
    send_speed(speed_var.get())
    send_move("back")

def move_left():
    # use turn speed regardless of slider, as you wanted
    send_speed(DEFAULT_SPEED_TURN)
    send_move("left")

def move_right():
    send_speed(DEFAULT_SPEED_TURN)
    send_move("right")

def move_stop():
    send_move("stop")

def move_brake():
    send_move("brake")

btn_forward = ttk.Button(move_frame, text="↑ Forward", command=move_forward)
btn_back    = ttk.Button(move_frame, text="↓ Back",    command=move_back)
btn_left    = ttk.Button(move_frame, text="← Left",    command=move_left)
btn_right   = ttk.Button(move_frame, text="Right →",   command=move_right)
btn_stop    = ttk.Button(move_frame, text="■ Stop",    command=move_stop)
btn_brake   = ttk.Button(move_frame, text="Brake",     command=move_brake)

# Grid in 3x3 style
btn_forward.grid(row=0, column=1, padx=5, pady=5)
btn_left.grid(   row=1, column=0, padx=5, pady=5)
btn_stop.grid(   row=1, column=1, padx=5, pady=5)
btn_right.grid(  row=1, column=2, padx=5, pady=5)
btn_back.grid(   row=2, column=1, padx=5, pady=5)
btn_brake.grid(  row=3, column=0, columnspan=3, sticky="ew", padx=5, pady=5)


# ---- Auto & Delivery ----
auto_frame = ttk.LabelFrame(main_frame, text="Auto / Delivery")
auto_frame.grid(row=3, column=0, columnspan=3, pady=(0,10), sticky="ew")

def auto_on():
    send_auto(True)

def auto_off():
    send_auto(False)

def delivery_start():
    send_delivery_start()

def delivery_cancel():
    send_delivery_cancel()

btn_auto_on  = ttk.Button(auto_frame, text="Auto ON",      command=auto_on)
btn_auto_off = ttk.Button(auto_frame, text="Auto OFF",     command=auto_off)
btn_deliv_on = ttk.Button(auto_frame, text="Start Delivery",  command=delivery_start)
btn_deliv_off= ttk.Button(auto_frame, text="Cancel Delivery", command=delivery_cancel)

btn_auto_on.grid(   row=0, column=0, padx=5, pady=5, sticky="ew")
btn_auto_off.grid(  row=0, column=1, padx=5, pady=5, sticky="ew")
btn_deliv_on.grid(  row=1, column=0, padx=5, pady=5, sticky="ew")
btn_deliv_off.grid( row=1, column=1, padx=5, pady=5, sticky="ew")


# ---- Servo Control ----
servo_frame = ttk.LabelFrame(main_frame, text="Servo / Compartment")
servo_frame.grid(row=4, column=0, columnspan=3, pady=(0,10), sticky="ew")

def servo_open():
    # 20 degrees = open in your code
    send_servo_angle(20)

def servo_close():
    # 90 degrees = closed in your code
    send_servo_angle(90)

btn_servo_open  = ttk.Button(servo_frame, text="Open (20°)",  command=servo_open)
btn_servo_close = ttk.Button(servo_frame, text="Close (90°)", command=servo_close)

btn_servo_open.grid( row=0, column=0, padx=5, pady=5, sticky="ew")
btn_servo_close.grid(row=0, column=1, padx=5, pady=5, sticky="ew")


# Expand columns so layout looks nicer
for c in range(3):
    main_frame.columnconfigure(c, weight=1)
    move_frame.columnconfigure(c, weight=1)
    auto_frame.columnconfigure(c, weight=1)
    servo_frame.columnconfigure(c, weight=1)


# =========================
# START MQTT + GUI LOOP
# =========================

def on_closing():
    print("[GUI] Closing, stopping MQTT loop...")
    mqtt_client.loop_stop()
    mqtt_client.disconnect()
    root.destroy()

root.protocol("WM_DELETE_WINDOW", on_closing)

mqtt_connect()
root.after(100, process_gui_queue)  # start handling MQTT→GUI updates

print("MediDash MQTT GUI running...")
root.mainloop()
