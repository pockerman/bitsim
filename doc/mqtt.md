\page bitsim_mqtt MQTT messages

# MQTT messages

A real sensor or actuator talks to bitsim through an MQTT broker: a board publishes what its
sensors read and what its actuators did, and subscribes to the commands for its actuators. bitsim's
MQTT backends read and write these messages, so the application that drives a simulated robot
drives the real one unchanged. This page is the convention every board and every backend follows.

## Topics

Every topic is

@code
<robot>/<device>/<stream>
@endcode

- `<robot>` is the robot's name, as its robot file gives it, such as `odysseus`;
- `<device>` is the sensor's or the actuator's name in the robot file, such as `imu`,
  `front-sonar` or `motors`;
- `<stream>` is one of
  - `data`: what a sensor reads, from the board;
  - `command`: what an actuator is to do, to the board;
  - `state`: what an actuator did, from the board.

So a robot's front sonar publishes on `odysseus/front-sonar/data`, and its motors are commanded on
`odysseus/motors/command` and report on `odysseus/motors/state`. A subscription to `odysseus/#`
sees the whole robot.

Each robot also has `<robot>/status`, retained, which the board sets when it connects, and which
the broker sets to its last will when the board drops off:

@code
{"online": true, "t": 0.0, "board": "arduino-nano-33-iot", "version": "1.0.0"}   on connecting
{"online": false}                                                                  its last will
@endcode

so a backend can tell a board that is gone from one that has nothing to say.

## The header

Every message is a JSON object, and every one has

| key | | |
| --- | --- | --- |
| `seq` | required | an integer the board counts up by one for each message on the topic. A gap is a lost message; a smaller one than the last, the board restarting |
| `t` | required | the board's clock when it measured, or when it sent a command [s], as a number with a fraction. It need not be wall time, only steady: the intervals between messages come from it |
| `stamp` | optional | the same moment in UTC, ISO 8601 with milliseconds, `"2026-12-09T14:03:21.125Z"`, from a board with a real clock, a Raspberry Pi or an ESP32 with NTP |

A command's `seq` is the application's; the actuator echoes the last one it acted on as `ack` in
its state, which gives the round trip, and tells the application when its commands stop arriving.

## In bitsim

`bitsim/network/messages.h` has what every backend needs for this, and none of it needs an MQTT
client:

- `topic(robot, device, stream)` and `status_topic(robot)` make the topics, and refuse a name an
  MQTT topic cannot have;
- \ref bitsim::network::MessageHeader "MessageHeader" reads and writes `seq`, `t` and `stamp`,
  with `utc_stamp()` and `parse_utc_stamp()` for the stamp;
- \ref bitsim::network::SequenceTracker "SequenceTracker" counts the messages lost and the times
  the board started again;
- \ref bitsim::network::StatusMessage "StatusMessage" is the robot's status.

The MQTT backends of the IMU, the infrared array, the ultrasonic sensor, the magnetometer, the
GPS receiver and the battery monitor read these messages through
\ref bitsim::sensors::backends::MQTT_SensorChannel "MQTT_SensorChannel", which rejects a message
without the header before the backend sees it and counts the messages lost. A robot file
names the robot once, in its `mqtt` section, and each device by its key:

@code{.json}
"mqtt": {"robot": "odysseus", "broker": "tcp://localhost:1883"},
"sensors": {"sensors": {"imu": {"type": "imu", "backend": "MQTT"}}}
@endcode

which reads the IMU on `odysseus/imu/data`. A device's section can set its own `broker`, or a
`device` name other than its key.

The DC motor board, \ref bitsim::boards::arduino::DCArduinoBoardImpl "DCArduinoBoardImpl", sends
\ref bitsim::boards::DCMotorsCommand "DCMotorsCommand" and reads
\ref bitsim::boards::DCMotorsState "DCMotorsState", on the topics of the robot and its `motors`
section. The sketch of \ref bitsim_example_real_dc_motors is a board that speaks them.

A servo on a board is \ref bitsim::actuators::backends::MQTT_ServoBackend "MQTT_ServoBackend", a
backend for an \ref bitsim::actuators::Servo "actuators::Servo" like the simulated one: it sends
\ref bitsim::boards::ServoCommand "ServoCommand", the angle or the pulse width, and reads
\ref bitsim::boards::ServoState "ServoState". A servo that measures no angle reads as the angle last
commanded.

## Units and axes

- SI units throughout: metres, seconds, radians, m/s, rad/s, volts, amperes; magnetic fields in
  micro tesla, uT, as magnetometers report them;
- a vector is an array `[x, y, z]` along the axes of the device;
- a device with several channels, such as a board with two motors, gives an array of one value
  per channel, in the order of its `channels` in the robot file;
- a reading that is not there, such as a range with no echo, is `null`.

Keys a backend does not know are ignored, so a board can send more than it needs to. A message
without a required key is not used, and is counted.

## Quality of service

| | QoS | retained |
| --- | --- | --- |
| `data` and `state` | 0 | no |
| `command` | 0 | no |
| `status` | 1 | yes |

Readings and commands are sent at the control rate, so a lost one is followed by another soon;
QoS 0 keeps them as quick as the broker can be. `seq` shows what was lost.

## Sensors

### IMU

`<robot>/<imu>/data`, an accelerometer and a gyroscope, such as an MPU-6050:

@code
{"seq": 812, "t": 81.234, "accel": [0.12, -0.03, 9.79], "gyro": [0.001, -0.002, 0.35]}
@endcode

| key | | |
| --- | --- | --- |
| `accel` | required | the specific force [m/s²]: the acceleration less gravity, so 9.81 up at rest |
| `gyro` | required | the angular velocity [rad/s] |
| `temp` | optional | the IMU's temperature [°C] |

### Infrared reflectance array

`<robot>/<array>/data`, one value per element, in the order of the elements:

@code
{"seq": 812, "t": 81.234, "values": [0.91, 0.12, 0.88]}
@endcode

`values` is the share of the infrared light the floor under each element reflects back, from 0 for
black to 1 for white: a board that reads the elements with an ADC divides by the reading over white.

### Ultrasonic range finder

`<robot>/<sonar>/data`:

@code
{"seq": 812, "t": 81.234, "distance": 0.62}
{"seq": 813, "t": 81.334, "distance": null}
@endcode

`distance` to the nearest echo [m], or `null` with no echo within range.

### 2D lidar

`<robot>/<lidar>/data`, one scan:

@code
{"seq": 812, "t": 81.234, "angle_min": -3.1416, "angle_increment": 0.0175,
 "range_max": 8.0, "ranges": [1.25, 1.27, null, ...]}
@endcode

`ranges` [m] from `angle_min` [rad], `angle_increment` [rad] apart, anticlockwise from the lidar's
x axis, seen from above; `null` for no return within `range_max` [m].

### Magnetometer

`<robot>/<magnetometer>/data`:

@code
{"seq": 812, "t": 81.234, "field": [19.6, -3.2, -44.8]}
@endcode

`field` [uT], as the magnetometer reads it: the board does not take off hard or soft iron; bitsim's
calibration does.

### GPS receiver

`<robot>/<gps>/data`, one fix:

@code
{"seq": 812, "t": 81.2, "fix": 1, "lat": 51.477912, "lon": -0.001473, "alt": 46.2,
 "vel": [1.21, 0.88, 0.0], "hdop": 0.9, "sats": 11}
@endcode

| key | | |
| --- | --- | --- |
| `fix` | required | the quality of the fix, as NMEA's GGA gives it: 0 none, 1 standalone, 2 differential, 4 RTK fixed, 5 RTK float |
| `lat`, `lon` | with a fix | [degrees], WGS84, north and east positive |
| `alt` | with a fix | above the WGS84 ellipsoid [m] |
| `vel` | optional | east, north and up [m/s] |
| `hdop` | optional | the horizontal dilution of precision |
| `sats` | optional | the satellites in the fix |

`t` is when the receiver measured the fix, not when the board sent it.

### Battery monitor

`<robot>/<battery>/data`, from a monitor such as an INA219:

@code
{"seq": 812, "t": 81.234, "voltage": 11.62, "current": 0.84, "soc": 0.71}
@endcode

| key | | |
| --- | --- | --- |
| `voltage` | required | at the terminals [V] |
| `current` | required | drawn from the battery [A]; negative while it charges |
| `soc` | optional | the state of charge, 0 empty to 1 full, if the board works it out |
| `cut_off` | optional | true once the protection has opened the battery |

### Odometry from a board

`<robot>/<odometry>/data`, a pose a board works out itself:

@code
{"seq": 812, "t": 81.234, "x": 1.25, "y": -0.40, "yaw": 0.52}
@endcode

`x`, `y` [m] and `yaw` [rad], in the frame the board started in.

### Camera

`<robot>/<camera>/data`, one frame:

@code
{"seq": 812, "t": 81.234, "format": "jpeg", "image": "/9j/4AAQSkZJRgABAQ..."}
@endcode

`image` is the frame, compressed as `format` says, in base64. That makes a frame a third larger
than its JPEG, but keeps it a message like every other: small frames, 320 x 240 or so, suit MQTT;
larger ones suit a stream, such as MJPEG over HTTP.

## Actuators

### DC motors

A board with one or more DC gear motors with encoders, run in speed control. To it,
`<robot>/<motors>/command`:

@code
{"seq": 12, "t": 81.234, "speed": [2.5, 2.5]}
@endcode

`speed`, the target speed of each output shaft [rad/s], in channel order. From it,
`<robot>/<motors>/state`:

@code
{"seq": 4095, "t": 81.240, "ack": 12, "angle": [41.85, 41.12], "speed": [2.49, 2.51],
 "current": [0.31, 0.29]}
@endcode

| key | | |
| --- | --- | --- |
| `ack` | required | the `seq` of the last command acted on |
| `angle` | required | each output shaft's angle from the board's start, from its encoder [rad] |
| `speed` | required | each output shaft's measured speed [rad/s] |
| `current` | optional | each motor's current [A] |

The board reports angles, not distances, so it needs no wheel radius: bitsim applies the robot's.

### Servo

To it, `<robot>/<servo>/command`, the angle, or the pulse width for a board that only passes it on:

@code
{"seq": 12, "t": 81.234, "angle": 0.35}
{"seq": 13, "t": 81.254, "pulse_us": 1667}
@endcode

`angle` [rad], or `pulse_us`, the width of the pulse [us]. From it, `<robot>/<servo>/state`:

@code
{"seq": 4095, "t": 81.240, "ack": 13}
{"seq": 4096, "t": 81.260, "ack": 13, "angle": 0.348, "current": 0.21}
@endcode

`ack` is required; `angle` [rad] and `current` [A] only from a servo that can measure them, as most
hobby servos cannot.

## From the formats before this convention

The formats bitsim used before are no longer read; a board that sends them has to be updated:

| | before | now |
| --- | --- | --- |
| topics | set per sensor, such as `odysseus/sonar`, or `bitsim/dc_board/command` and `/state` | `<robot>/<device>/<stream>` |
| time | an optional `timestamp`, `"2026-11-18 10:15:02"`, or `t_ms`, the board's milliseconds | `t` [s], required, and an optional `stamp` |
| sequence | only the motor board, `seq` and `ack` | `seq` on every message, `ack` on every state |
| ultrasonic | `distance` with a `unit`, m, cm or mm | `distance` [m], `null` with no echo |
| motors | `left_speed`, `right_speed`; `left_distance` [m] in the state | `speed` [rad/s] per channel; `angle` [rad] per channel |
| camera | the frame in base64, alone | a message with `format` and `image` |
