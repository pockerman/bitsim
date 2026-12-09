\page bitsim_example_gps_odometry_fusion GPS and odometry, fused

A robot that counts its wheels' turns and integrates its gyroscope, dead reckoning, knows where it
is from one moment to the next, but drifts further off the longer it drives. A GPS receiver does
not drift, but it is metres off, and under trees or bridges it has no fix at all. This example
drives a robot around a field with both, and fuses them with an extended Kalman filter.

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install.

## The GPS receiver

\ref bitsim::sensors::backends::SIM_GPSBackend "SIM_GPSBackend" simulates one. The simulation gives
it the truth every step, east, north and up in metres from an origin, and it reports fixes in
latitude, longitude and altitude, five a second, each measured a tenth of a second before it is
ready. Its error has two parts:

- a **drift**, which wanders slowly: a Gauss-Markov process of 1.5 m and a time constant of a
  minute, the error of the satellites' orbits and clocks and of the atmosphere. Two fixes a second
  apart are off by nearly the same;
- **noise**, 0.8 m, new each fix.

\ref bitsim::geometry::LocalTangentPlane "LocalTangentPlane" turns the fixes into east and north
again, on the WGS84 ellipsoid.

## The filter

\ref bitsim::estimation::DiffDriveEKF "DiffDriveEKF" predicts the robot's position, heading and
gyroscope bias from the encoders and the gyroscope, and
\ref bitsim::estimation::DiffDriveEKF::update_position "update_position" corrects it with each new
fix, through its gate. The encoders read 2 % long and the gyroscope has a bias of 0.3°/s: dead
reckoning alone drifts by metres a lap.

## Running the example

@code{.sh}
./gps_odometry_fusion
@endcode

## Output

@code
1. Three laps of a square at 1.5 m/s
  the encoders read 2 % long, the gyroscope has a bias of 0.3 degrees/s;
  GPS at 5 Hz, about 1.7 m off, and none from 120 to 150 s

    time [s]   off by [m]: dead reckoning     GPS  fused   fused sigma [m]
          24                          2.1     1.7    4.3               0.3
          48                          6.3     0.7    3.2               0.3
          72                          9.9     1.1    1.9               0.3
          96                         11.5     2.0    2.2               0.3
         120                         13.4     2.8    2.9               0.3
         144                         17.7       -    5.1               0.7
         168                         21.1     0.4    1.0               0.3
         192                         22.3     1.5    1.4               0.3
         216                         24.3     2.4    2.4               0.3
         240                         28.2     2.7    1.1               0.3
         264                         30.8     3.2    2.5               0.3
         288                         31.5     1.8    1.6               0.3

2. Over the whole drive
    position from      rms [m]  worst [m]
    dead reckoning       17.37      32.84
    GPS                   2.34       5.93
    fused, with GPS       2.28       5.10
    fused, no GPS         4.17       5.16

  the gyroscope's bias: 0.300 degrees/s, the filter's estimate 0.344
@endcode

**Dead reckoning** drifts all the way, to 33 m by the end of the three laps.

**GPS** is about 2 m off all the way, and nothing for the half minute under the trees.

**Fused**, the position is never more than about 5 m off, and through the outage the filter
carries on with the encoders and the gyroscope: it is at most 5.2 m off through it, where dead
reckoning is 18 m off by then. With the fixes it is a little better than GPS alone, 2.28 m rms to
2.34, and 5.1 m at worst to 5.9: it smooths the noise of the fixes away, but not their drift.
Odometry cannot see the drift, so no filter can take it out; only a better receiver, or a
correction from a base station, can.

**The filter's sigma** is only 0.3 m, while it is 2 m off. The filter assumes that the error of
each fix is new, so that averaging five a second soon makes it sure of where it is. But the drift is
nearly the same from one fix to the next, and averaging does not shrink it. A filter that is to
know how well it knows should be told so: with a larger sigma for the fixes, fewer of them, or the
drift as a state of its own.

The filter also learns the gyroscope's bias, 0.34°/s to the true 0.30, from how the fixes keep
pulling its heading round.

## Things to try

1. Give the receiver no drift, `horizontal_drift = 0`. How much better is the fused position than
   GPS alone now?
2. Make the outage two minutes long. How far off does the filter get, and why does the bias it has
   learnt help?
3. Raise the sigma of the fixes in the filter to 5 m. Does its sigma now match how far off it is?

## The code

The Python version, `gps_odometry_fusion.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python gps_odometry_fusion.py`. It prints the same as the C++ version.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include gps_odometry_fusion.cpp
- <b class="tab-title">Python</b>
  \include gps_odometry_fusion.py

</div>
