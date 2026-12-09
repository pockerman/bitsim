"""bitsim.sensors and bitsim.estimation: a simulated magnetometer, and its calibration."""

import math

import numpy as np
import pytest

from bitsim.estimation import MagnetometerCalibration, magnetic_heading, tilt_compensated_heading
from bitsim.geometry import YawPitchRoll, from_yaw_pitch_roll, rot_z
from bitsim.sensors import MagnetometerSensor, SIM_MagnetometerBackend


def distorted():
    m = SIM_MagnetometerBackend()
    e = SIM_MagnetometerBackend.Errors()
    e.soft_iron = np.array([[1.1, 0.05, 0.0], [0.05, 0.9, 0.0], [0.0, 0.0, 1.0]])
    e.hard_iron = [15.0, -8.0, 5.0]
    m.errors = e
    return m


def test_reads_the_field_and_the_heading():
    m = SIM_MagnetometerBackend()
    m.orientation = rot_z(0.7)
    b = m.read_values()
    assert b == pytest.approx([20.0 * math.cos(0.7), -20.0 * math.sin(0.7), -45.0])
    assert magnetic_heading(b) == pytest.approx(0.7)
    m.set_orientation_source(lambda: rot_z(-1.2))
    assert magnetic_heading(m.read_values()) == pytest.approx(-1.2)
    m.orientation = from_yaw_pitch_roll(YawPitchRoll(1.0, 0.3, -0.2))
    m.set_orientation_source(lambda: from_yaw_pitch_roll(YawPitchRoll(1.0, 0.3, -0.2)))
    assert tilt_compensated_heading(m.read_values(), -0.2, 0.3) == pytest.approx(1.0)

    sensor = MagnetometerSensor(SIM_MagnetometerBackend(), "compass")
    sensor.init()
    sensor.read_values()
    assert sensor.field == pytest.approx([20.0, 0.0, -45.0])
    assert sensor.sensor_units == "UT"


def test_calibrates_a_ground_robot():
    m = distorted()
    calibration = MagnetometerCalibration()
    for i in range(72):
        m.orientation = rot_z(i * math.pi / 36.0)
        calibration.add(m.read_values())
    assert not calibration.fit()  # all in one plane
    assert calibration.fit_planar()
    assert calibration.offset[:2] == pytest.approx([15.0, -8.0])
    for psi in (0.3, 2.0, -2.8):
        m.orientation = rot_z(psi)
        heading = magnetic_heading(calibration.apply(m.read_values()))
        assert math.remainder(heading - psi, 2.0 * math.pi) == pytest.approx(0.0, abs=1e-9)
    assert calibration.correction.shape == (3, 3)
