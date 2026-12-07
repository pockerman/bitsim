"""A quadrotor in free flight, with the rotor speeds of a short climb.

The quadrotor data is taken from https://sal.aalto.fi/publications/pdf-files/eluu11_public.pdf

The Python version of quadrotor_dynamics.cpp; it prints the same and writes the same state.csv.

Usage: python quadrotor_dynamics.py
"""

import math

import numpy as np

from bitsim.dynamics import QuadrotorDynamics, QuadrotorDynamicsConfig


def motor_speed(t):
    """The speed of each of the four rotors [rad/s] at time t [s]"""
    if t <= 0.1:
        w = 500 * t + 625.0
    elif t <= 0.4:
        w = -416.66 * t + 716.66
    elif t <= 0.5:
        w = 750.0 * t + 250.0
    else:
        w = 625.0
    return np.full(4, w)


def main():
    config = QuadrotorDynamicsConfig(mass=0.468, l=0.225, k_1=2.980e-6, k_2=1.140e-7,
                                     Jx=4.856e-3, Jy=4.856e-3, Jz=8.801e-3, dt=0.0001)
    # it starts at rest at the origin, level: position in NED, velocities in the body frame
    dynamics = QuadrotorDynamics(config)

    names = ["t", "x", "y", "height", "u", "v", "w", "p", "q", "r", "phi", "theta", "psi",
             "w0", "w1", "w2", "w3"]
    with open("state.csv", "w") as csv:
        csv.write("#" + ",".join(names) + ",\n")
        T = 2.0
        time = 0.0
        step = 0
        while time < T:
            omega_motor = motor_speed(time)
            dynamics.integrate(omega_motor)

            p = dynamics.position
            v = dynamics.velocity
            omega = dynamics.angular_velocity
            euler = [(a * 180.0) / math.pi for a in dynamics.euler_angles]

            # z is down in NED: the height is -z
            row = [time, p[0], p[1], -p[2], *v, *omega, *euler, *omega_motor]
            csv.write(",".join(f"{x:g}" for x in row) + "\n")
            if step % 1000 == 0:
                print(f"t = {time:g} s, height {-p[2]:g} m, climbing at {-v[2]:g} m/s, "
                      f"rotors at {omega_motor[0]:g} rad/s")
            step += 1
            time += config.dt


if __name__ == "__main__":
    main()
