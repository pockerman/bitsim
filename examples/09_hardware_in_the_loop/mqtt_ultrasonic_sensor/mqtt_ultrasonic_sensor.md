\page bitsim_example_mqtt_ultrasonic_sensor A real ultrasonic sensor over MQTT

\ref bitsim_example_chrono_ultrasonic_sensor with the backend swapped: the readings come from a
sensor on a board that publishes them over MQTT, read by
\ref bitsim::sensors::backends::MQTT_UltrasonicBackend "MQTT_UltrasonicBackend". The program reads
the sensor the same way.

## What you need

- bitsim built with MQTT; see \ref bitsim_install;
- an MQTT broker on `localhost:1883`, such as Mosquitto;
- something that publishes readings on the topic `odysseus/sonar/data`: a board with an HC-SR04,
  or `feed.py` in this example's directory, which needs Python and `paho-mqtt`.

## The messages

The sonar is the device `sonar` of the robot `odysseus`, so, by the
\ref bitsim_mqtt "MQTT convention", its readings are on `odysseus/sonar/data`. Each is a JSON object with the header of
the convention, the count `seq`, the board's clock `t` [s] and, optionally, the UTC `stamp`, and
the distance to the nearest echo in metres, or `null` with no echo:

@code
{"seq": 812, "t": 81.234, "stamp": "2026-12-09T14:03:21.125Z", "distance": 0.62}
{"seq": 813, "t": 81.434, "stamp": "2026-12-09T14:03:21.325Z", "distance": null}
@endcode

`feed.py` publishes one every 0.2 s, of an obstacle that comes from 5 m to 0.5 m and goes away
again every 20 s: beyond the sonar's 4 m it hears no echo, which the backend reads as
`max_distance`, nothing in range. It also publishes the retained `odysseus/status`, and leaves
`{"online": false}` there as its last will.

The example prints each new reading, what the sensor returns for it, and how many messages were
lost on the way, which the backend counts from the gaps in `seq`. A message that is not a reading,
or has no header, is rejected and counted; the sensor keeps its last reading.

## Running the example

@code{.sh}
mosquitto            # the broker, if none is running
./mqtt_ultrasonic_sensor
python feed.py       # in another terminal
@endcode

The robot of the line following examples reads its sonar through the same backend when its robot
file gives it the backend `MQTT`. The name of the robot comes from the `mqtt` section of the robot file,
and the name of the device from its key; see \ref bitsim_sensors.

## The code

<div class="tabbed">

- <b class="tab-title">mqtt_ultrasonic_sensor.cpp</b>
  \include mqtt_ultrasonic_sensor.cpp
- <b class="tab-title">feed.py</b>
  \include mqtt_ultrasonic_sensor/feed.py

</div>
