\page bitsim_example_mqtt_camera Camera frames over MQTT

A camera on a robot sends its pictures to the laptop. Here each frame is a JPEG, base64 encoded, in
an MQTT message of the \ref bitsim_mqtt "MQTT convention", and the example decodes it with
\ref bitsim::sensors::CameraMessage "CameraMessage" and shows it with OpenCV.
\ref bitsim_example_pi_camera_line_following streams a Raspberry Pi camera over HTTP instead, which
suits a continuous stream better.

## What you need

- bitsim built with MQTT and OpenCV; see \ref bitsim_install;
- an MQTT broker on `localhost:1883`, such as Mosquitto;
- `camera_feed.py` in this example's directory, which needs Python, `opencv-python` and
  `paho-mqtt`, and a camera that OpenCV can open as device 0.

## Running the example

@code{.sh}
mosquitto              # the broker, if none is running
./mqtt_camera
python camera_feed.py  # in another terminal
@endcode

`camera_feed.py` plays the camera `camera` of the robot `odysseus`, and publishes a frame every 2 s
on `odysseus/camera/data`:

@code
{"seq": 12, "t": 24.03, "stamp": "2026-12-09T14:03:21.125Z", "format": "jpeg", "image": "/9j/4AAQSkZJRgABAQ..."}
@endcode

The example shows each frame it receives in a window, with its `seq` and how many frames were lost
on the way, and waits for a key before the next one; Esc stops it.

## The code

<div class="tabbed">

- <b class="tab-title">mqtt_camera.cpp</b>
  \include mqtt_camera.cpp
- <b class="tab-title">camera_feed.py</b>
  \include mqtt_camera/camera_feed.py

</div>
