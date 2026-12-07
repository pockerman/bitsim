"""LQR, MPC and the successive-loop-closure autopilot fly the same manoeuvre with the Aerosonde.

Trimmed at 25 m/s and 100 m, the aircraft is told to turn from north to east at 5 s and to climb
to 120 m at 30 s. LQR and MPC control the deviation from the trim with the linearised model; MPC
also keeps the bank within 25 degrees and the pitch within 15 degrees of the trim. The example
compares the three by their bank and pitch, and by how they turn and climb.

The Python version of fixed_wing_lqr_mpc.cpp; it prints the same. It has no --record: the
pictures of the C++ version are drawn with OpenCV.

Usage: python fixed_wing_lqr_mpc.py
"""

import math
import sys

import numpy as np

from bitsim.control import FixedWingAutopilot, FixedWingCommands, LinearMPC, QPStatus, discretise
from bitsim.control import dlqr
from bitsim.dynamics import (FixedWingControls, FixedWingDynamics, FixedWingParameters, fw,
                             linearise, trim_level_flight)

PI = math.pi
DEG = PI / 180.0
STEP = 0.01  # of the dynamics [s]
CONTROL_PERIOD = 0.05  # all three run at 20 Hz [s]
AIRSPEED = 25.0  # [m/s]
ALTITUDE = 100.0  # [m]
TURN_AT = 5.0  # the heading goes from 0 to 90 degrees [s]
CLIMB_AT = 30.0  # the altitude goes from 100 m to 120 m [s]
DURATION = 60.0  # [s]
HORIZON = 60  # MPC plans 3 s
MAX_BANK = 25.0 * DEG
MAX_PITCH = 15.0 * DEG  # from the trim
PENALTY = 2.0e4  # of a bank or a pitch beyond its bound

# The states LQR and MPC control: all but the position over the ground
STATES = [fw.PD, fw.U, fw.V, fw.W, fw.PHI, fw.THETA, fw.PSI, fw.P, fw.Q, fw.R]


def controls_vector(c):
    return np.array([c.elevator, c.aileron, c.rudder, c.throttle])


def to_controls(u):
    return FixedWingControls(elevator=u[0], aileron=u[1], rudder=u[2], throttle=u[3])


def deviation(aircraft, trim, heading_ref, altitude_ref):
    """The state of the aircraft less the trim, with the altitude and heading errors"""
    x = aircraft.state
    dx = np.array([x[i] - trim.state[i] for i in STATES])
    dx[0] = x[fw.PD] + altitude_ref
    dx[6] = math.remainder(x[fw.PSI] - heading_ref, 2.0 * PI)
    return dx


def main():
    p = FixedWingParameters.aerosonde()
    trim = trim_level_flight(p, AIRSPEED, ALTITUDE, 0.0)
    linear = linearise(p, trim)
    A = linear.A[np.ix_(STATES, STATES)]
    B = linear.B[STATES, :]
    model = discretise(A, B, CONTROL_PERIOD)
    Q = np.diag([16.0, 1, 1, 1, 25, 100, 100, 4, 4, 4])
    R = np.diag([100.0, 100, 100, 25])
    lqr = dlqr(model.A, model.B, Q, R)
    u_trim = controls_vector(trim.controls)

    mpc = LinearMPC(10, 4, HORIZON)
    mpc.set_model(model.A, model.B)
    mpc.set_weights(Q, R)
    u_lo = np.array([-p.max_elevator, -p.max_aileron, -p.max_rudder, 0.0])
    u_hi = np.array([p.max_elevator, p.max_aileron, p.max_rudder, p.max_throttle])
    mpc.set_input_bounds(u_lo - u_trim, u_hi - u_trim)
    x_lo = np.full(10, -np.inf)
    x_hi = np.full(10, np.inf)
    x_lo[4], x_hi[4] = -MAX_BANK, MAX_BANK
    x_lo[5], x_hi[5] = -MAX_PITCH, MAX_PITCH
    mpc.set_state_bounds(x_lo, x_hi, PENALTY)

    autopilot = FixedWingAutopilot(p)
    aircraft = [FixedWingDynamics(p, trim.state) for _ in range(3)]
    names = ["LQR", "MPC", "autopilot"]
    tracks = [{"bank": [], "pitch": [], "heading": [], "altitude": []} for _ in names]
    controls = [trim.controls] * 3
    unsolved = 0
    n_solves = 0
    steps = int(math.floor(DURATION / STEP + 0.5))
    every = int(math.floor(CONTROL_PERIOD / STEP + 0.5))
    for k in range(steps + 1):
        t = k * STEP
        heading_ref = 0.0 if t < TURN_AT else 90.0 * DEG
        altitude_ref = ALTITUDE if t < CLIMB_AT else ALTITUDE + 20.0
        if k % every == 0:
            controls[0] = to_controls(u_trim - lqr.K @ deviation(aircraft[0], trim, heading_ref,
                                                                 altitude_ref))
            controls[1] = to_controls(u_trim + mpc.solve(deviation(aircraft[1], trim, heading_ref,
                                                                   altitude_ref)))
            unsolved += 0 if mpc.status == QPStatus.SOLVED else 1
            n_solves += 1
            commands = FixedWingCommands(airspeed=AIRSPEED, altitude=altitude_ref,
                                         course=heading_ref)
            controls[2] = autopilot.update(aircraft[2], commands, CONTROL_PERIOD)
            for a, track in zip(aircraft, tracks):
                x = a.state
                track["bank"].append(x[fw.PHI])
                track["pitch"].append(x[fw.THETA])
                track["heading"].append(x[fw.PSI])
                track["altitude"].append(a.altitude)
        for a, c in zip(aircraft, controls):
            a.step(c, STEP)

    print("%-10s  %9s  %10s  %22s  %18s  %14s  %10s  %20s" % (
        "", "max bank", "max pitch", "turn: heading overshoot", "within 2 deg after", "lowest",
        "climb: max", "within 0.5 m after"))
    for name, track in zip(names, tracks):
        bank = pitch = overshoot = top = 0.0
        turned = climbed = -1.0
        lowest = ALTITUDE
        for j in range(len(track["bank"])):
            t = j * CONTROL_PERIOD
            bank = max(bank, abs(track["bank"][j]))
            pitch = max(pitch, abs(track["pitch"][j]))
            if TURN_AT < t < CLIMB_AT:
                off = math.remainder(track["heading"][j] - 90.0 * DEG, 2.0 * PI)
                overshoot = max(overshoot, off)
                lowest = min(lowest, track["altitude"][j])
                if turned < 0.0 and abs(off) < 2.0 * DEG:
                    turned = t - TURN_AT
            if t > CLIMB_AT:
                top = max(top, track["altitude"][j])
                if climbed < 0.0 and abs(track["altitude"][j] - ALTITUDE - 20.0) < 0.5:
                    climbed = t - CLIMB_AT
        print("%-10s  %5.1f deg  %6.1f deg  %18.1f deg  %16.1f s  %12.1f m  %8.1f m  %18.1f s" % (
            name, bank / DEG, pitch / DEG, overshoot / DEG, turned, lowest, top, climbed))
    print(f"\nMPC solved {n_solves} QPs, {unsolved} of them not to the tolerance")

    mpc_track = tracks[1]
    mpc_bank = max(abs(b) for b in mpc_track["bank"])
    ok = (mpc_bank < MAX_BANK + 1.0 * DEG and
          abs(math.remainder(mpc_track["heading"][-1] - 90.0 * DEG, 2.0 * PI)) < 1.0 * DEG and
          abs(mpc_track["altitude"][-1] - ALTITUDE - 20.0) < 0.5)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
