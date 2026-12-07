"""The Kalman filter estimates a constant from noisy measurements of it.

The example is taken from the paper An Introduction to the Kalman Filter by Greg Welch and Gary
Bishop, https://www.cs.unc.edu/~welch/media/pdf/kalman_intro.pdf: a voltage of -0.37727 V is
measured with noise of standard deviation 0.1 V, once a second for 50 s.

The Python version of kalman_filter.cpp; it prints the same and writes the same state.csv, the
time and the estimate, as plot.py expects. It draws the noise with bitsim.random, the C++
generators, so that the measurements are those of the C++ version.

Usage: python kalman_filter.py
"""

import numpy as np

from bitsim.estimation import KalmanFilter
from bitsim.random import MT19937, NormalDistribution

DT = 1.0
SIM_TIME = 50.0
STD = 0.1  # of the measurement noise
MU = -0.37727  # the voltage measured


def main():
    # the noise of the measurements, from one generator for the whole run
    generator = MT19937(42)
    noise = NormalDistribution(MU, STD)

    # the state is the voltage: it stays the same, x = F x with F = 1, and is measured, z = H x
    kf = KalmanFilter(F=np.array([[1.0]]), H=np.array([[1.0]]), x0=np.array([0.0]),
                      P=np.array([[1.0]]), Q=np.array([[1.0e-5]]), R=np.array([[STD * STD]]),
                      B=np.array([[0.0]]))

    n_steps = int(SIM_TIME / DT)
    print(f"Expected number of time steps: {n_steps}")
    rows = []
    current_time = 0.0
    while current_time <= SIM_TIME:
        z = np.array([noise(generator)])
        kf.predict(u=np.array([0.0]), w=np.array([0.0]))
        kf.update(z=z)
        estimate = kf.state[0]
        print(f"Time: {current_time:g} solution {estimate:g}")
        rows.append((current_time, estimate))
        current_time += DT

    with open("state.csv", "w") as csv:
        for t, x in rows:
            csv.write(f"{t:g},{x:g}\n")


if __name__ == "__main__":
    main()
