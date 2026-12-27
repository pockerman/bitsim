\page bitsim_example_ekf_sensor_fusion_mqtt Sensor fusion over MQTT with an extended Kalman filter

\ref bitsim_example_extended_kalman_filter ran the filter on data it made itself. Here the data
comes over MQTT, as it would from a robot: a Python program simulates a robot that drives a circle
and publishes its noisy GPS fixes and the noisy motion its wheels measure, and the C++ program fuses
them with
\ref bitsim::estimation::ExtendedKalmanFilter "ExtendedKalmanFilter" and publishes the estimate back.
The filter is the same as in the other examples: MQTT only carries the readings in and the estimate
out.

## What you need

- bitsim built with MQTT; see \ref bitsim_install;
- an MQTT broker on `localhost:1883`, such as Mosquitto;
- Python with `paho-mqtt`, `numpy`, `scipy` and `matplotlib`, for `extended_kalman_filter.py`.

## The model

The state is \f$(x, y, \psi, v)\f$: the position, the heading and the speed. The input is the speed
and the rate of turn, \f$u = (v, \omega)\f$, and the motion over a step \f$\Delta t\f$ = 0.1 s is

\f[
x \mathrel{+}= v \cos\psi\, \Delta t, \qquad y \mathrel{+}= v \sin\psi\, \Delta t, \qquad
\psi \mathrel{+}= \omega\, \Delta t
\f]

and \f$v\f$ is the speed of the input. `MotionModel` in the code implements it, with its Jacobian
\f$F\f$ and \f$L = I\f$, so that the noise \f$Q\f$ adds to the state as it is; `GPSModel` says
that the GPS measures \f$x\f$ and \f$y\f$. The covariances are those of the Python program:
\f$Q\f$ for the motion, \f$R\f$ = I for the GPS.

## The topics

The messages are those of the \ref bitsim_mqtt "MQTT convention", for the robot `odysseus`:

| Topic | From | What |
| ----- | ---- | ---- |
| `odysseus/gps/data` | Python | a GPS fix, `{"seq": 12, "t": 1.3, "fix": 1, "lat": 51.4779, "lon": -0.0015, "alt": 46.0}` |
| `odysseus/drive/data` | Python | the measured speed and rate of turn, `{"seq": 12, "t": 1.3, "v": 1.02, "w": 0.13}` |
| `odysseus/ekf/data` | C++ | the estimate, `{"seq": 12, "t": 1.3, "x": 0.29, "y": -0.25, "yaw": 0.01, "v": 2.17}` |

A GPS receiver gives latitude and longitude, not metres. The Python program places its circle around
an `ORIGIN` and turns each noisy position into a fix there; the C++ program turns the fix back into
metres east and north of the same `ORIGIN` with a
\ref bitsim::geometry::LocalTangentPlane "LocalTangentPlane", which is what the filter measures.

The Python program publishes a fix and then the motion of the same step, with the same `seq`. For
each fix the C++ program takes the motion from its
\ref bitsim::network::MqttSubscriber "MqttSubscriber", checks that the two are of the same step,
predicts with the motion, corrects with the fix, and publishes the state with an
\ref bitsim::network::MqttPublisher "MqttPublisher":

@code{.cpp}
const auto z = read_gps(gps_topic.poll(timeout), plane);
const auto u = read_input(input_topic.poll(std::chrono::milliseconds(1000)));
if (!z || !u || z->first != u->first) { ++n_bad; continue; } // not of the same step
ekf.predict(u->second);
ekf.update(gps, z->second, R);
@endcode

\ref bitsim::sensors::GPSMessage "GPSMessage" reads the fix, and a message without a fix, or that
does not match its motion, is counted as unusable. It waits up to a minute for the first reading, and stops when none has come for 5 s.

## Running the example

@code{.sh}
mosquitto                                  # the broker, if none is running
./ekf_sensor_fusion_mqtt                   # in one terminal; or ./ekf_sensor_fusion_mqtt tcp://host:1883
python extended_kalman_filter.py           # in another, from this example's directory
@endcode

The Python program drives for 50 s, in real time. It also runs its own filter on the same data and
prints its estimate next to the one it receives, which is a step behind.

## Output

@code
Listening on tcp://localhost:1883 for odysseus/gps/data and odysseus/drive/data; the estimate goes to odysseus/ekf/data
Start extended_kalman_filter.py now

  step    gps x    gps y   est x [m]  est y [m]  yaw [deg]  v [m/s]
     1    0.373   -0.496       0.295     -0.255       -0.1    2.166
     2   -0.061    0.194       0.304     -0.085        7.8    1.978
     3    0.804   -0.565       0.604     -0.229        0.2    2.239
...
   499   -9.337    7.258      -9.642      7.396      291.9   -0.059
   500   -9.158    6.955      -9.533      7.184      293.6    0.818

No GPS reading for 5 s: 500 steps, 0 readings that could not be used
@endcode

The readings are random, so each run differs. Over the 500 steps the C++ filter and the Python one
agree to within the 1 mm the program prints. The GPS readings are scattered by about 0.5 m; the
estimate is smoother. The speed in the state is the input's, which is noisy, as the model takes
\f$v\f$ from the input and does not filter it.

## The code

<div class="tabbed">

- <b class="tab-title">ekf_sensor_fusion_mqtt.cpp</b>
  \include ekf_sensor_fusion_mqtt.cpp
- <b class="tab-title">extended_kalman_filter.py</b>
  \include ekf_sensor_fusion_mqtt/extended_kalman_filter.py
- <b class="tab-title">plot.py</b>
  \include ekf_sensor_fusion_mqtt/plot.py

</div>
