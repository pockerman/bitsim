"""
Plays the board of the mqtt_camera example: the camera of the robot "odysseus", which publishes a
frame every 2 s on odysseus/camera/data, in the format of the bitsim MQTT convention (doc/mqtt.md):
the header, "format": "jpeg", and the JPEG of the frame in base64 as "image".

Run it with a broker on localhost:1883, such as mosquitto, and a camera, next to the example.
"""

import base64
import datetime
import json
import time

import cv2
import paho.mqtt.client as mqtt

BROKER = "localhost"
PORT = 1883
ROBOT = "odysseus"
DEVICE = "camera"
DATA_TOPIC = f"{ROBOT}/{DEVICE}/data"
STATUS_TOPIC = f"{ROBOT}/status"
PERIOD = 2.0  # [s]


def utc_stamp() -> str:
    now = datetime.datetime.now(datetime.timezone.utc)
    return now.strftime("%Y-%m-%dT%H:%M:%S.") + f"{now.microsecond // 1000:03d}Z"


def main():
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("Could not open the camera")
        return

    # paho-mqtt 2 asks which callback API to use; 1.x has no such choice
    api = getattr(mqtt, "CallbackAPIVersion", None)
    client = mqtt.Client(api.VERSION2) if api else mqtt.Client()
    # if the feeder dies, the broker tells everyone the board is gone
    client.will_set(STATUS_TOPIC, json.dumps({"online": False}), qos=1, retain=True)
    client.connect(BROKER, PORT, 60)
    client.loop_start()

    start = time.monotonic()
    client.publish(STATUS_TOPIC, json.dumps({"online": True, "t": 0.0, "board": "camera_feed.py"}),
                   qos=1, retain=True)
    print(f"Publishing frames on {DATA_TOPIC}. Press Ctrl+C to stop.")
    seq = 0
    try:
        while True:
            ok, frame = cap.read()
            t = time.monotonic() - start
            if not ok:
                continue
            ok, jpeg = cv2.imencode(".jpg", frame)
            if not ok:
                continue
            message = {"seq": seq, "t": round(t, 3), "stamp": utc_stamp(), "format": "jpeg",
                       "image": base64.b64encode(jpeg.tobytes()).decode("ascii")}
            client.publish(DATA_TOPIC, json.dumps(message), qos=0)
            print(f"Frame {seq} sent")
            seq += 1
            time.sleep(PERIOD)
    except KeyboardInterrupt:
        print("Stopping...")
    cap.release()
    client.publish(STATUS_TOPIC, json.dumps({"online": False}), qos=1, retain=True).wait_for_publish()
    client.loop_stop()
    client.disconnect()


if __name__ == "__main__":
    main()
