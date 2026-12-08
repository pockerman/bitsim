"""A quadrotor in two dimensions: an LQR designed on the planar model flies the planar model and
the full quadrotor the same way.

The planar model has six states, the position east and down, the roll and their rates, and two
inputs, the thrust and the roll torque. An LQR designed on it, at hover, moves the drone 3 m east
and 1 m up. The same controller then flies the full twelve-state quadrotor, whose rotor speeds
quadrotor_mixer works out from the thrust and the torque. The example exits with an error if
either does not get there, or if the two do not fly the same way.

The Python version of planar_quadrotor.cpp; it prints the same.

Usage: python planar_quadrotor.py
"""

import math
import sys

import numpy as np

from bitsim.control import QuadrotorFlightController, discretise, dlqr, quadrotor_mixer
from bitsim.dynamics import (PlanarQuadrotorDynamics, QuadrotorDynamics, QuadrotorDynamicsConfig,
                             QuadrotorLayout, to_planar_state, to_quadrotor_state)

# where each value is in a planar state, and in its input
Y, Z, PHI, Y_DOT, Z_DOT, PHI_DOT = range(6)
THRUST, TORQUE = 0, 1

STEP_SIZE = 0.001  # [s] of the dynamics
CONTROL_PERIOD = 0.01  # [s] the LQR runs at 100 Hz
SUB_STEPS = 10  # dynamics steps per control period
MOVE_AT = 1.0  # when the target moves [s]
DURATION = 8.0  # [s]
PRINT_PERIOD = 0.5  # [s]
ARRIVED = 0.05  # within this of the target, the drone has arrived [m]


def quadrotor_config():
    """The quadrotor of the other quadrotor examples"""
    return QuadrotorDynamicsConfig(mass=0.468, l=0.225, k_1=2.980e-6, k_2=1.140e-7, Jx=4.856e-3,
                                   Jy=4.856e-3, Jz=8.801e-3, dt=STEP_SIZE, drag=0.25)


def hover_at(east, down):
    """Hover at a point: level and still"""
    x = np.zeros(6)
    x[Y], x[Z] = east, down
    return x


def max_roll_torque(config, thrust, max_rotor_speed):
    """The largest roll torque the rotors can give with the thrust, none of them stopped or at its
    fastest. quadrotor_mixer clamps each rotor to what it can do, and a clamped rotor no longer
    gives only roll: it pitches and yaws the drone too, out of the plane"""
    a = thrust / (4.0 * config.k_1)
    room = max(0.0, min(a, max_rotor_speed**2 - a))
    # a roll of tau takes s = tau / (2 l k_1) from one rotor and gives it to the other on the plus
    # layout, tau / (4 d k_1) from two and to two on the X, with d = l / sqrt(2)
    arm = 2.0 * config.l if config.layout == QuadrotorLayout.PLUS else 4.0 * config.l / math.sqrt(2.0)
    return arm * config.k_1 * room


class Flight:
    """A drone, the planar model or the full one, and how it flew"""

    def __init__(self):
        self.max_roll = 0.0  # [rad]
        self.arrived_at = -1.0  # when it came within ARRIVED of the target for good [s]

    def record(self, x, target, time):
        self.max_roll = max(self.max_roll, abs(x[PHI]))
        off = math.hypot(x[Y] - target[Y], x[Z] - target[Z])
        if off > ARRIVED:
            self.arrived_at = -1.0
        elif self.arrived_at < 0.0 and time > MOVE_AT:
            self.arrived_at = time


def main():
    config = quadrotor_config()
    max_rotor_speed = QuadrotorFlightController(config).max_rotor_speed
    max_thrust = 4.0 * config.k_1 * max_rotor_speed**2

    start = hover_at(0.0, -2.0)
    goal = hover_at(3.0, -3.0)
    planar = PlanarQuadrotorDynamics(config, start)
    full = QuadrotorDynamics(config, to_quadrotor_state(start))
    u_hover = planar.hover_input()

    # the model linearised at hover, in closed form, and held over a control period
    continuous = planar.hover_model()
    model = discretise(continuous.A, continuous.B, CONTROL_PERIOD)

    # Bryson's rule: each weight is one over the square of how much is acceptable: 0.5 m of
    # position, 0.3 rad of roll, 1 m/s, 2 rad/s; 2 N of thrust and 0.05 N m of torque
    Q = np.diag([4, 4, 11, 1, 1, 0.25])
    R = np.diag([0.25, 400])
    K, _ = dlqr(model.A, model.B, Q, R)
    print("LQR designed on the planar model at hover, K =")
    for name, row in zip(("thrust", "torque"), K):
        print(f"  {name}" + "".join(f" {k:8.3f}" for k in row))

    planar_flight, full_flight = Flight(), Flight()
    most_apart = 0.0  # the largest distance between the two drones [m]
    out_of_plane = 0.0  # the full drone's largest north position, pitch or yaw

    def control(x, target):
        """the LQR, u = u_hover - K (x - x_target); a rotor cannot push down, nor more than its
        motor allows, so the thrust and then the torque are limited to what the rotors can give"""
        u = u_hover - K @ (x - target)
        u[THRUST] = min(max(u[THRUST], 0.0), max_thrust)
        max_torque = max_roll_torque(config, u[THRUST], max_rotor_speed)
        u[TORQUE] = min(max(u[TORQUE], -max_torque), max_torque)
        return u

    print("\n time [s]   planar east, up [m]   full east, up [m]   apart [m]")
    steps = int(math.floor(DURATION / CONTROL_PERIOD + 0.5))
    print_every = int(math.floor(PRINT_PERIOD / CONTROL_PERIOD + 0.5))
    for k in range(steps + 1):
        time = k * CONTROL_PERIOD
        target = start if time < MOVE_AT else goal
        x_planar = planar.state
        x_full = to_planar_state(full)

        planar_flight.record(x_planar, target, time)
        full_flight.record(x_full, target, time)
        apart = math.hypot(x_planar[Y] - x_full[Y], x_planar[Z] - x_full[Z])
        most_apart = max(most_apart, apart)
        out_of_plane = max(out_of_plane, abs(full.position[0]), abs(full.theta), abs(full.psi))
        if k % print_every == 0:
            print(f"  {time:7.1f}   ({x_planar[Y]:5.2f}, {-x_planar[Z]:5.2f})          "
                  f"({x_full[Y]:5.2f}, {-x_full[Z]:5.2f})         {apart:7.4f}")
        if k == steps:
            break

        u_planar = control(x_planar, target)
        u_full = control(x_full, target)
        rotors = quadrotor_mixer(config, u_full[THRUST], np.array([u_full[TORQUE], 0.0, 0.0]),
                                 max_rotor_speed)
        for _ in range(SUB_STEPS):
            planar.step(u_planar, STEP_SIZE)
            full.integrate(list(rotors))

    print(f"\n          largest roll [rad]   within {ARRIVED:.2f} m of the target after [s]")
    print(f"planar    {planar_flight.max_roll:18.3f}   {planar_flight.arrived_at - MOVE_AT:37.2f}")
    print(f"full      {full_flight.max_roll:18.3f}   {full_flight.arrived_at - MOVE_AT:37.2f}")
    # out of the plane by no more than rounding, or by how much
    stayed = ("the full drone stayed in the plane" if out_of_plane < 1.0e-9 else
              f"the full drone left the plane by {out_of_plane:.1e}")
    print(f"\nThe two were at most {most_apart:.4f} m apart; {stayed}")

    if planar_flight.arrived_at < 0.0 or full_flight.arrived_at < 0.0:
        print("A drone did not get to the target")
        return 1
    if most_apart > ARRIVED or out_of_plane > 1.0e-6:
        print("The full drone did not fly as the planar one")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
