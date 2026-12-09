\page bitsim_example_magnetometer_heading The heading from a magnetometer

\ref bitsim_example_imu_heading turns a robot by the heading its gyroscope works out, and shows
that it drifts by the gyroscope's bias. A magnetometer does not drift: it reads the Earth's
magnetic field, whose horizontal part points to magnetic north whatever the robot has done. But
the robot distorts that field, with the magnets of its motors and its steel and iron, by tens of
degrees. This example calibrates the distortion away, and fuses the two sensors.

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install.

## The magnetometer

\ref bitsim::sensors::backends::SIM_MagnetometerBackend "SIM_MagnetometerBackend" simulates a
three axis magnetometer. It takes the body's orientation from the simulation, rotates the Earth's
field into the body's axes, and distorts it as a real robot would:

- *hard iron*, magnetised material on the robot, adds a field that turns with it: every reading is
  offset by the same 15, -8 and 5 uT here, next to an Earth's field of 20 uT horizontal;
- *soft iron*, material the Earth's field magnetises, bends the field: the readings that should lie
  on a sphere lie on an ellipsoid;
- the motors add a field that grows with their current, here with the robot's speed;
- and there is noise of 0.3 uT, and a resolution of 0.1 uT.

The heading of a level robot is then \f$\psi = \mathrm{atan2}(-b_y, b_x)\f$:
\ref bitsim::estimation::magnetic_heading() "magnetic_heading".

## Calibration

Turned every way, the readings would lie on an ellipsoid; a ground robot only turns about its
vertical axis, so they lie on an ellipse. Before it drives, the robot spins twice on the spot, and
\ref bitsim::estimation::MagnetometerCalibration::fit_planar "MagnetometerCalibration::fit_planar"
fits an ellipse to the readings, by least squares. Its centre is the offset to take off, and its
shape the stretch to undo: the corrected readings lie on a circle, and give the heading.

## Fusing

The gyroscope is smooth from one moment to the next, but drifts; the calibrated magnetometer does
not drift, but is noisy and disturbed by the motors. A complementary filter takes the best of both:
each step it turns the heading by what the gyroscope measured, then pulls it towards the
magnetometer's heading by \f$\Delta t / \tau\f$ of the difference, with \f$\tau\f$ = 2 s. So the
gyroscope decides over seconds, and the magnetometer over the long run.

## Running the example

@code{.sh}
./magnetometer_heading
@endcode

## Output

@code
1. Calibrating: two turns on the spot
  400 readings; the hard iron is (15.0, -8.0) uT, the fit finds (14.0, -6.6)
  over the spin the heading is off by up to 60.8 degrees raw, 2.7 calibrated

2. Two laps of a square: 10 s legs at 0.5 m/s, 90 degree turns
  the heading's error [degrees]
    time [s]  heading  gyroscope     raw  calibrated   fused
         5.0        0        2.4     9.6         2.2     2.7
        17.0       90        8.4   -28.0        -1.7    -1.8
        29.0      180       14.4   -48.8        -1.9    -1.3
        41.0      -90       20.6    56.6         3.1     4.2
        53.0        0       26.5     9.5         1.9     3.0
        65.0       90       32.6   -29.3        -2.4    -1.8
        77.0      180       38.7   -52.4        -4.0    -1.4
        89.0      -90       44.5    57.6         4.0     4.2

3. Over the whole drive
    heading from       rms [degrees]  worst [degrees]
    gyroscope                   27.8             48.1
    raw magnetometer            40.1             60.3
    calibrated                   2.8              7.0
    fused                        2.5              4.6
@endcode

**The calibration.** Raw, the heading is off by up to 61° over the spin: the hard iron, almost as
strong as the Earth's horizontal field, pulls every reading towards it. Calibrated, it is off by
less than 3°. The fit puts the offset at (14.0, -6.6) uT, not at the hard iron's (15.0, -8.0):
the soft iron also bends the 45 uT vertical field into x and y, by (-0.9, 1.35) uT, which for a
level robot is the same as more hard iron. The fit finds the offset the robot actually sees.

**The drive.** The gyroscope's bias of 0.5°/s, left in, adds up to 48° over the 96 s of the drive.
The raw magnetometer is off by tens of degrees, and by how much depends on the heading. Calibrated,
the magnetometer is within 7°: what is left is mostly the motors' field, which the spin, standing
on the spot, could not see. Fused, the heading is within 4.6°, smoother than the magnetometer's
and without the gyroscope's drift.

## Things to try

1. Calibrate with the motors running, driving in a circle instead of spinning on the spot. Does the
   motors' field still matter?
2. Tilt the robot, on a ramp, and use
   \ref bitsim::estimation::tilt_compensated_heading() "tilt_compensated_heading" with the roll and
   pitch.
3. Shorten \f$\tau\f$ to 0.2 s, and lengthen it to 20 s. Which errors come back?

## The code

The Python version, `magnetometer_heading.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python magnetometer_heading.py`. It prints the same as the C++ version.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include magnetometer_heading.cpp
- <b class="tab-title">Python</b>
  \include magnetometer_heading.py

</div>
