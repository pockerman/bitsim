"""bitsim.control: the controllers reach what they are asked for."""

import math

import numpy as np
import pytest

from bitsim.control import (
    FixedWingAutopilot, FixedWingCommands, FixedWingMission, LinearMPC, LQRController,
    MissionPhase, MissionWaypoint, PIDController, QPStatus, QuadrotorFlightController, RCCommand,
    Runway, discretise, dlqr, lqr, quadrotor_mixer)
from bitsim.dynamics import (FixedWingDynamics, FixedWingParameters, QuadrotorDynamics,
                             QuadrotorDynamicsConfig, QuadrotorLayout, fw, quadrotor_torques)


def quadrotor_config(layout=QuadrotorLayout.PLUS):
    return QuadrotorDynamicsConfig(mass=0.468, l=0.225, k_1=2.980e-6, k_2=1.140e-7, Jx=4.856e-3,
                                   Jy=4.856e-3, Jz=8.801e-3, dt=0.001, drag=0.25, layout=layout)


def test_pid_drives_a_first_order_plant_to_the_target():
    pid = PIDController(2.0, 1.0, 0.0)
    x, dt = 0.0, 0.01
    for _ in range(2000):
        x += dt * (-x + pid(x, 1.0, dt))
    assert x == pytest.approx(1.0, abs=1.0e-3)


def test_lqr_stabilises_a_double_integrator():
    A = np.array([[0.0, 1.0], [0.0, 0.0]])
    B = np.array([[0.0], [1.0]])
    K, P = lqr(A, B, np.eye(2), np.eye(1))
    assert np.all(np.linalg.eigvals(A - B @ K).real < 0.0)
    d = discretise(A, B, 0.1)
    Kd, _ = dlqr(d.A, d.B, np.eye(2), np.eye(1))
    assert np.all(abs(np.linalg.eigvals(d.A - d.B @ Kd)) < 1.0)
    controller = LQRController(Kd)
    x = np.array([1.0, 0.0])
    for _ in range(200):
        x = d.A @ x + d.B @ controller(x)
    assert np.linalg.norm(x) < 1.0e-3


def test_mpc_respects_the_input_bounds():
    d = discretise(np.array([[0.0, 1.0], [0.0, 0.0]]), np.array([[0.0], [1.0]]), 0.1)
    mpc = LinearMPC(2, 1, 20)
    mpc.set_model(d.A, d.B)
    mpc.set_weights(np.eye(2), 0.1 * np.eye(1))
    mpc.set_input_bounds(np.array([-0.5]), np.array([0.5]))
    x = np.array([2.0, 0.0])
    for _ in range(150):
        u = mpc.solve(x)
        assert mpc.status == QPStatus.SOLVED
        assert abs(u[0]) <= 0.5 + 1.0e-3
        x = d.A @ x + d.B @ u
    assert np.linalg.norm(x) < 0.05
    assert len(mpc.predicted_states) == 21


def test_mixer_gives_the_thrust_and_the_torques():
    c = quadrotor_config()
    tau = np.array([0.01, -0.02, 0.003])
    w = quadrotor_mixer(c, 5.0, tau, 2000.0)
    s = w ** 2
    assert c.k_1 * s.sum() == pytest.approx(5.0)
    assert c.l * c.k_1 * (s[3] - s[1]) == pytest.approx(tau[0])
    assert c.k_2 * (s[0] - s[1] + s[2] - s[3]) == pytest.approx(tau[2])


def test_flight_controller_hovers_and_rolls_right():
    c = quadrotor_config()
    q = QuadrotorDynamics(c)
    fc = QuadrotorFlightController(c)
    hover = RCCommand(throttle=fc.hover_throttle, armed=True)
    for _ in range(3000):
        q.integrate(fc.rotor_speeds(hover, q))
    assert np.linalg.norm(q.position) == pytest.approx(0.0, abs=1.0e-9)
    roll = RCCommand(throttle=fc.hover_throttle, roll=0.5, armed=True)
    for _ in range(1000):
        q.integrate(fc.rotor_speeds(roll, q))
    assert q.phi == pytest.approx(0.5 * fc.parameters.max_tilt, abs=0.01)
    assert q.position[1] > 0.1


def test_autopilot_holds_course_altitude_and_airspeed():
    p = FixedWingParameters.aerosonde()
    ap = FixedWingAutopilot(p)
    aircraft = FixedWingDynamics(p, ap.trim.state)
    commands = FixedWingCommands(airspeed=20.0, altitude=120.0, course=math.pi / 2.0)
    for _ in range(4000):  # 40 s
        aircraft.step(ap.update(aircraft, commands, 0.01), 0.01)
    assert math.remainder(aircraft.course - math.pi / 2.0, 2.0 * math.pi) == pytest.approx(
        0.0, abs=0.01)
    assert aircraft.altitude == pytest.approx(120.0, abs=0.5)
    assert aircraft.airspeed == pytest.approx(20.0, abs=0.2)


def test_mission_takes_off_flies_the_route_and_lands():
    p = FixedWingParameters.aerosonde()
    x = np.zeros(12)
    x[fw.PD] = -p.gear[0].position[2]
    aircraft = FixedWingDynamics(p, x)
    mission = FixedWingMission(FixedWingAutopilot(p), Runway(length=400.0, width=20.0),
                               [MissionWaypoint(600.0, 0.0, 50.0), MissionWaypoint(600.0, 400.0, 60.0),
                                MissionWaypoint(-650.0, 300.0, 45.0)])
    phases = [mission.phase]
    while aircraft.time < 400.0 and mission.phase != MissionPhase.STOPPED:
        aircraft.step(mission.update(aircraft, 0.01), 0.01)
        if mission.phase != phases[-1]:
            phases.append(mission.phase)
    assert phases[-1] == MissionPhase.STOPPED
    assert MissionPhase.FLARE in phases
    assert mission.touchdown is not None and abs(mission.touchdown.across) < 1.0


def test_x_layout_mixer_inverts_the_torques_and_flies():
    c = quadrotor_config(QuadrotorLayout.X)
    tau = np.array([0.01, -0.02, 0.003])
    w = quadrotor_mixer(c, 5.0, tau, 2000.0)
    np.testing.assert_allclose(quadrotor_torques(c, w), tau, atol=1.0e-12)
    q = QuadrotorDynamics(c)
    fc = QuadrotorFlightController(c)
    stick = RCCommand(throttle=fc.hover_throttle, roll=0.5, pitch=0.5, armed=True)
    for _ in range(1000):
        q.integrate(fc.rotor_speeds(stick, q))
    assert q.position[0] > 0.1 and q.position[1] > 0.1  # ahead and to the right
