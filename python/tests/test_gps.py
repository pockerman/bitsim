"""bitsim.sensors and bitsim.geometry: a simulated GPS receiver, and the Earth's coordinates."""

import math

import pytest

from bitsim.estimation import DiffDriveEKF, DiffDriveMap
from bitsim.geometry import (WGS84_A, Geodetic, LocalTangentPlane, ecef_to_geodetic,
                             geodetic_to_ecef)
from bitsim.sensors import GPSSensor, SIM_GPSBackend
from bitsim.trajectory import RoundedRectangle

GREENWICH = Geodetic(51.4779, -0.0015, 45.0)


def test_coordinates():
    assert geodetic_to_ecef(Geodetic(0.0, 0.0, 0.0))[0] == pytest.approx(WGS84_A)
    back = ecef_to_geodetic(geodetic_to_ecef(GREENWICH))
    assert tuple(back) == pytest.approx(tuple(GREENWICH), abs=1e-6)
    plane = LocalTangentPlane(GREENWICH)
    north = plane.to_enu(Geodetic(GREENWICH.latitude + 0.001, GREENWICH.longitude, 45.0))
    assert north[1] == pytest.approx(111.25, abs=0.05)
    assert plane.to_enu(plane.to_geodetic([100.0, -50.0, 2.0])) == pytest.approx(
        [100.0, -50.0, 2.0], abs=1e-6)


def test_receiver():
    gps = SIM_GPSBackend(GREENWICH, 5.0)
    errors = SIM_GPSBackend.Errors()
    errors.horizontal_noise = errors.vertical_noise = 0.0
    errors.horizontal_drift = errors.vertical_drift = 0.0
    errors.velocity_noise = errors.latency = 0.0
    gps.errors = errors
    assert not gps.fix.valid
    gps.update(0.0, [10.0, 20.0, 0.0], [1.0, 0.0, 0.0])
    assert gps.fix.valid
    assert gps.fix_position() == pytest.approx([10.0, 20.0, 0.0], abs=1e-6)
    gps.outage = True
    gps.update(0.2, [10.0, 20.0, 0.0], [1.0, 0.0, 0.0])
    assert not gps.fix.valid
    sensor = GPSSensor(gps)
    sensor.init()
    sensor.read_values()
    assert not sensor.fix.valid
    with pytest.raises(ValueError):
        gps.update(0.1, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0])  # the time went back


def test_ekf_takes_a_position():
    track = DiffDriveMap(RoundedRectangle(1.0, 1.0, 0.2), [])
    ekf = DiffDriveEKF(track, DiffDriveEKF.Pose(3.0, -2.0, 0.0), DiffDriveEKF.Parameters(),
                       (5.0, 0.01, 0.001))
    for _ in range(20):
        ekf.predict(0.0, 0.0, 0.1)
        assert ekf.update_position(0.0, 0.0, 1.0).accepted
    assert math.hypot(ekf.pose.x, ekf.pose.y) < 0.15
