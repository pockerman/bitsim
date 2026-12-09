"""The heading of a robot from its magnetometer.

A ground robot drives two laps of a square, and works out which way it faces from a gyroscope,
which drifts by its bias, and from a magnetometer, which reads the Earth's field distorted by the
robot itself: the magnets of its motors and its steel offset the readings, its iron bends them.
Before it drives, the robot spins twice on the spot and fits an ellipse to the readings, which
takes most of that off. The example compares the heading from the gyroscope alone, from the raw
and the calibrated magnetometer, and from the two fused with a complementary filter.

The Python version of magnetometer_heading.cpp; it prints the same.

Usage: python magnetometer_heading.py
"""

import math

import numpy as np

from bitsim.estimation import GyroHeading, MagnetometerCalibration, magnetic_heading
from bitsim.geometry import rot_z
from bitsim.printing import print_title
from bitsim.random import MT19937, NormalDistribution
from bitsim.sensors import SIM_MagnetometerBackend

PI = 3.14159265358979323846
DT = 0.02                     # 50 readings a second [s]
GYRO_BIAS = 0.5 * PI / 180.0  # [rad/s]
GYRO_NOISE = 0.003            # [rad/s]
TAU = 2.0                     # the time constant of the complementary filter [s]
SPEED = 0.5                   # on the straight legs [m/s]


def error_degrees(estimate, truth):
    """The difference of two angles, in degrees in [-180, 180]"""
    return math.remainder(estimate - truth, 2.0 * PI) * 180.0 / PI


def heading_degrees(heading):
    """The heading in degrees, in [-180, 180], with no -0 for what rounds to zero"""
    d = math.remainder(heading, 2.0 * PI) * 180.0 / PI
    return 0.0 if abs(d) < 0.5 else d


class Errors:
    def __init__(self):
        self.squares = 0.0
        self.worst = 0.0

    def add(self, e):
        self.squares += e * e
        self.worst = max(self.worst, abs(e))


def main():
    # the magnetometer on the robot: its soft and hard iron, noise and resolution
    magnetometer = SIM_MagnetometerBackend()
    e = SIM_MagnetometerBackend.Errors()
    e.soft_iron = np.array([[1.10, 0.05, 0.02], [0.05, 0.90, -0.03], [0.02, -0.03, 1.02]])
    e.hard_iron = [15.0, -8.0, 5.0]
    e.noise = 0.3
    e.resolution = 0.1
    magnetometer.errors = e
    rng = MT19937(1)
    gyro_noise = NormalDistribution(0.0, GYRO_NOISE)

    heading = 0.0  # the truth [rad]

    def read_magnetometer(speed):
        magnetometer.orientation = rot_z(heading)
        # the motors' field grows with their current, with the speed the robot drives at
        load = speed / SPEED
        magnetometer.disturbance = [1.2 * load, -0.6 * load, 0.4 * load]
        return magnetometer.read_values()

    print_title("1. Calibrating: two turns on the spot")
    calibration = MagnetometerCalibration()
    spin = []
    spin_rate = PI / 2.0
    for _ in range(round(8.0 / DT)):
        b = read_magnetometer(0.0)
        calibration.add(b)
        spin.append((heading, b))
        heading += spin_rate * DT
    calibration.fit_planar()
    raw_spin, calibrated_spin = Errors(), Errors()
    for truth, b in spin:
        raw_spin.add(error_degrees(magnetic_heading(b), truth))
        calibrated_spin.add(error_degrees(magnetic_heading(calibration.apply(b)), truth))
    offset = calibration.offset
    print(f"  {calibration.n_readings} readings; the hard iron is ({e.hard_iron[0]:.1f}, "
          f"{e.hard_iron[1]:.1f}) uT, the fit finds ({offset[0]:.1f}, {offset[1]:.1f})")
    print(f"  over the spin the heading is off by up to {raw_spin.worst:.1f} degrees raw, "
          f"{calibrated_spin.worst:.1f} calibrated")

    print_title("2. Two laps of a square: 10 s legs at 0.5 m/s, 90 degree turns")
    print("  the heading's error [degrees]")
    print("    time [s]  heading  gyroscope     raw  calibrated   fused")
    legs = []
    for _ in range(8):
        legs.append((10.0, 0.0, SPEED))
        legs.append((2.0, PI / 4.0, 0.0))
    heading = math.remainder(heading, 2.0 * PI)
    gyro = GyroHeading(heading, 0.0)  # no calibration: the bias stays in
    fused = heading
    gyro_errors, raw_errors, calibrated_errors, fused_errors = Errors(), Errors(), Errors(), Errors()
    time = 0.0
    step = 0
    for duration, turn_rate, speed in legs:
        for k in range(round(duration / DT)):
            heading += turn_rate * DT
            rate = turn_rate + GYRO_BIAS + gyro_noise(rng)
            gyro.update(rate, DT)
            b = read_magnetometer(speed)
            raw = magnetic_heading(b)
            calibrated = magnetic_heading(calibration.apply(b))
            # the gyroscope over seconds, the magnetometer over the long run
            fused += rate * DT
            fused += DT / TAU * math.remainder(calibrated - fused, 2.0 * PI)
            time += DT
            step += 1

            g = error_degrees(gyro.heading, heading)
            r = error_degrees(raw, heading)
            c = error_degrees(calibrated, heading)
            f = error_degrees(fused, heading)
            gyro_errors.add(g)
            raw_errors.add(r)
            calibrated_errors.add(c)
            fused_errors.add(f)
            # halfway along each straight leg
            if speed > 0.0 and k == round(5.0 / DT):
                print(f"{time:12.1f}{heading_degrees(heading):9.0f}{g:11.1f}{r:8.1f}{c:12.1f}"
                      f"{f:8.1f}")

    print_title("3. Over the whole drive")
    print("    heading from       rms [degrees]  worst [degrees]")
    for name, errors in (("gyroscope", gyro_errors), ("raw magnetometer", raw_errors),
                         ("calibrated", calibrated_errors), ("fused", fused_errors)):
        print(f"    {name:<19}{math.sqrt(errors.squares / step):13.1f}{errors.worst:17.1f}")


if __name__ == "__main__":
    main()
