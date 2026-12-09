"""
Plays the board of the mqtt_ultrasonic_sensor example: a sonar on the robot "odysseus" that
publishes a reading every 0.2 s on odysseus/sonar/data, in the format of the bitsim MQTT
convention (doc/mqtt.md). An obstacle comes towards the sonar from 5 m and goes away again; beyond
the sonar's 4 m it hears no echo, and says so with "distance": null.

Run it with a broker on localhost:1883, such as mosquitto, next to the example.
"""

import datetime
import json
import math
import time

import paho.mqtt.client as mqtt

BROKER = "localhost"
PORT = 1883
ROBOT = "odysseus"
DEVICE = "sonar"
DATA_TOPIC = f"{ROBOT}/{DEVICE}/data"
STATUS_TOPIC = f"{ROBOT}/status"
MAX_RANGE = 4.0  # [m]
PERIOD = 0.2  # [s]


def utc_stamp() -> str:
    now = datetime.datetime.now(datetime.timezone.utc)
    return now.strftime("%Y-%m-%dT%H:%M:%S.") + f"{now.microsecond // 1000:03d}Z"


def main():
    # paho-mqtt 2 asks which callback API to use; 1.x has no such choice
    api = getattr(mqtt, "CallbackAPIVersion", None)
    client = mqtt.Client(api.VERSION2) if api else mqtt.Client()
    # if the feeder dies, the broker tells everyone the board is gone
    client.will_set(STATUS_TOPIC, json.dumps({"online": False}), qos=1, retain=True)
    client.connect(BROKER, PORT, 60)
    client.loop_start()

    start = time.monotonic()
    client.publish(STATUS_TOPIC, json.dumps({"online": True, "t": 0.0, "board": "feed.py"}),
                   qos=1, retain=True)
    print(f"Publishing on {DATA_TOPIC}. Press Ctrl+C to stop.")
    seq = 0
    try:
        while True:
            t = time.monotonic() - start
            # an obstacle between 0.5 m and 5 m, there and back every 20 s
            d = 2.75 - 2.25 * math.cos(2.0 * math.pi * t / 20.0)
            message = {"seq": seq, "t": round(t, 3), "stamp": utc_stamp(),
                       "distance": round(d, 3) if d <= MAX_RANGE else None}
            client.publish(DATA_TOPIC, json.dumps(message), qos=0)
            seq += 1
            time.sleep(PERIOD)
    except KeyboardInterrupt:
        print("Stopping...")
    client.publish(STATUS_TOPIC, json.dumps({"online": False}), qos=1, retain=True).wait_for_publish()
    client.loop_stop()
    client.disconnect()


if __name__ == "__main__":
    main()
