"""Balancing a pole on a cart near the end of its track, with LQR and with MPC.

The cart starts 1.5 m out with the pole leaning 0.4 rad. LQR balances the pole but does not
know about the end of the track; MPC plans 0.8 s ahead with the cart kept within 2.3 m, and
balances the pole without going off the end.

The Python version of cart_pole_lqr_mpc.cpp; it prints the same. It has no --record: the
pictures of the C++ version are drawn with OpenCV.

Usage: python cart_pole_lqr_mpc.py
"""

import math
import sys

import numpy as np

from bitsim.control import LinearMPC, LQRController, QPStatus, discretise, dlqr
from bitsim.dynamics import CartPoleDynamics, CartPoleParameters

X, THETA = 0, 2  # where the cart's position and the pole's angle are in the state

DT = 0.02  # the control period [s]
DURATION = 6.0  # [s]
X0 = 1.5  # where the cart starts [m]
THETA0 = 0.4  # how far the pole leans, towards +x [rad]
TRACK_BOUND = 2.3  # what MPC keeps the cart within, 0.1 m short of the end [m]
HORIZON = 40  # the steps MPC plans, 0.8 s
PENALTY = 1000.0  # of a cart beyond TRACK_BOUND


def simulate(name, controller):
    """Run the cart-pole from the start for DURATION with the controller, a function of the
    state"""
    state = np.zeros(4)
    state[X], state[THETA] = X0, THETA0
    cart_pole = CartPoleDynamics(CartPoleParameters(), state)
    run = {"name": name, "states": [], "forces": [], "max_x": 0.0, "off_track": False}
    for _ in range(int(math.floor(DURATION / DT + 0.5)) + 1):
        x = cart_pole.state
        force = cart_pole.limit(controller(x))
        run["states"].append(x)
        run["forces"].append(force)
        run["max_x"] = max(run["max_x"], x[X])
        run["off_track"] = run["off_track"] or cart_pole.off_track()
        cart_pole.step(force, DT)
    return run


def show(run):
    print(f"\n{run['name']}\n  time [s]   cart [m]   pole [rad]   force [N]")
    for k in range(0, len(run["states"]), 25):
        x = run["states"][k]
        print(f"  {k * DT:8.2f}   {x[X]:8.3f}   {x[THETA]:10.3f}   {run['forces'][k]:9.2f}")
    where = "off the end of the track" if run["off_track"] else "on the track"
    print(f"  furthest the cart went: {run['max_x']:.3f} m, {where}")


def main():
    model = CartPoleDynamics()
    linear = model.linearise()
    discrete = discretise(linear.A, linear.B, DT)
    Q = np.diag([1.0, 0.1, 10.0, 0.1])
    R = 0.1 * np.eye(1)
    max_force = model.parameters.max_force

    lqr = dlqr(discrete.A, discrete.B, Q, R)
    lqr_controller = LQRController(lqr.K)
    lqr_controller.set_input_bounds(np.array([-max_force]), np.array([max_force]))
    K = lqr.K
    print(f"LQR gain K = [{K[0, 0]:.2f} {K[0, 1]:.2f} {K[0, 2]:.2f} {K[0, 3]:.2f}]")

    mpc = LinearMPC(4, 1, HORIZON)
    mpc.set_model(discrete.A, discrete.B)
    mpc.set_weights(Q, R)
    mpc.set_input_bounds(np.array([-max_force]), np.array([max_force]))
    mpc.set_state_bounds(np.array([-TRACK_BOUND, -np.inf, -np.inf, -np.inf]),
                         np.array([TRACK_BOUND, np.inf, np.inf, np.inf]), PENALTY)

    lqr_run = simulate("LQR", lambda x: lqr_controller.control(x)[0])
    count = {"unsolved": 0, "iterations": 0}

    def mpc_control(x):
        force = mpc.solve(x)[0]
        count["unsolved"] += 0 if mpc.status == QPStatus.SOLVED else 1
        count["iterations"] += mpc.iterations
        return force

    mpc_run = simulate("MPC", mpc_control)
    show(lqr_run)
    show(mpc_run)
    n = len(mpc_run["states"])
    print(f"\nMPC solved {n} QPs, {count['unsolved']} of them not to the tolerance, with "
          f"{count['iterations'] / n:.0f} iterations on average")

    last = mpc_run["states"][-1]
    balanced = abs(last[THETA]) < 0.01 and abs(last[X]) < 0.1
    sys.exit(0 if not mpc_run["off_track"] and balanced else 1)


if __name__ == "__main__":
    main()
