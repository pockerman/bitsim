"""bitsim.dynamics: the motion models behave as the physics says."""

import math

import numpy as np
import pytest

from bitsim.dynamics import (
    BicycleVehicleModelDynamics, BicycleVehicleModelDynamicsConfig, CartPoleDynamics,
    CartPoleParameters, DiffDriveDynamics, FixedWingControls, FixedWingDynamics,
    FixedWingParameters, QuadrotorDynamics, QuadrotorDynamicsConfig, flight_modes, fw, linearise,
    trim_level_flight)


def quadrotor_config(**changes):
    values = dict(mass=0.468, l=0.225, k_1=2.980e-6, k_2=1.140e-7, Jx=4.856e-3, Jy=4.856e-3,
                  Jz=8.801e-3, dt=0.001)
    values.update(changes)
    return QuadrotorDynamicsConfig(**values)


def test_quadrotor_state_from_a_dict_or_a_sequence():
    q = QuadrotorDynamics(quadrotor_config(), {"z": 2.0, "psi": 0.5})
    assert q.state["z"] == 2.0 and q.psi == 0.5 and q.state["x"] == 0.0
    assert list(q.state) == QuadrotorDynamics.state_names
    q = QuadrotorDynamics(quadrotor_config(), np.arange(12.0))
    np.testing.assert_array_equal(q.state_vector, np.arange(12.0))
    with pytest.raises(KeyError):
        QuadrotorDynamics(quadrotor_config(), {"altitude": 1.0})
    with pytest.raises(ValueError):
        QuadrotorDynamics(quadrotor_config(), [0.0] * 11)


def test_quadrotor_hovers_when_the_rotors_carry_its_weight():
    c = quadrotor_config()
    q = QuadrotorDynamics(c)
    w = math.sqrt(c.mass * 9.81 / (4.0 * c.k_1))
    for _ in range(1000):  # 1 s
        q.integrate([w] * 4)
    assert np.linalg.norm(q.position) == pytest.approx(0.0, abs=1.0e-3)


def test_quadrotor_falls_freely_without_its_rotors():
    q = QuadrotorDynamics(quadrotor_config())
    for _ in range(1000):
        q.integrate([0.0] * 4)
    assert abs(q.position[2]) == pytest.approx(0.5 * 9.81, rel=0.01)


def test_fixed_wing_trimmed_flight_stays_trimmed():
    p = FixedWingParameters.aerosonde()
    t = trim_level_flight(p, 25.0)
    assert t.converged
    aircraft = FixedWingDynamics(p, t.state)
    for _ in range(2000):  # 20 s
        aircraft.step(t.controls, 0.01)
    assert aircraft.altitude == pytest.approx(100.0, abs=0.05)
    assert aircraft.airspeed == pytest.approx(25.0, abs=0.01)
    assert aircraft.state[fw.PN] == pytest.approx(500.0, abs=0.5)


def test_fixed_wing_falls_freely_when_still_in_the_air():
    p = FixedWingParameters()
    x = np.zeros(12)
    x[fw.PD] = -1000.0
    aircraft = FixedWingDynamics(p, x)
    for _ in range(50):
        aircraft.step(FixedWingControls(), 0.01)
    # half a second, too slow for the air to push much yet
    assert aircraft.altitude == pytest.approx(1000.0 - 0.5 * 9.81 * 0.25, abs=0.05)


def test_fixed_wing_modes_of_a_small_uav():
    p = FixedWingParameters.aerosonde()
    model = linearise(p, trim_level_flight(p, 25.0))
    assert model.A.shape == (12, 12) and model.B.shape == (12, 4)
    modes = {m.name: m for m in flight_modes(model)}
    assert {"short period", "phugoid", "Dutch roll", "roll", "spiral"} <= set(modes)
    assert modes["short period"].natural_frequency > 10.0 * modes["phugoid"].natural_frequency
    assert modes["roll"].eigenvalue.real < -5.0


def test_fixed_wing_rotation_is_a_rotation():
    R = FixedWingDynamics.rotation(0.1, -0.2, 1.3)
    np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1.0e-12)
    assert np.linalg.det(R) == pytest.approx(1.0)


def test_fixed_wing_parameters_can_change():
    p = FixedWingParameters.aerosonde()
    p.mass = 13.5
    aircraft = FixedWingDynamics(p, trim_level_flight(p, 25.0).state)
    assert aircraft.parameters.mass == 13.5
    assert p.aspect_ratio == pytest.approx(p.b ** 2 / p.S)


def test_cart_pole_keeps_its_energy_without_a_force():
    cp = CartPoleDynamics(CartPoleParameters(), np.array([0.0, 0.0, 0.3, 0.0]))
    e0 = cp.energy(cp.state)
    for _ in range(1000):
        cp.step(0.0, 0.001)
    assert cp.energy(cp.state) == pytest.approx(e0, rel=1.0e-4)
    lin = cp.linearise()
    assert lin.A.shape == (4, 4) and lin.B.shape == (4,)


def test_diff_drive_drives_straight_and_turns():
    dd = DiffDriveDynamics(dt=0.01)
    for _ in range(100):
        dd.integrate(v=1.0, w=0.0)
    assert dd.x == pytest.approx(1.0) and dd.y == pytest.approx(0.0)
    dd = DiffDriveDynamics(DiffDriveDynamics.Version.V1, dt=0.01, state={"Theta": 0.0})
    for _ in range(100):
        dd.integrate(v=0.0, w=math.pi / 2.0)
    assert dd.theta == pytest.approx(math.pi / 2.0)


def test_bicycle_drives_straight():
    b = BicycleVehicleModelDynamics(BicycleVehicleModelDynamicsConfig(dt=0.01, L=2.5))
    for _ in range(100):
        b.integrate(v=2.0, delta=0.0)
    assert b.state["X"] == pytest.approx(2.0)
    assert b.state["Y"] == pytest.approx(0.0)
