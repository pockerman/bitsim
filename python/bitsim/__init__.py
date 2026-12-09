"""bitsim: Python bindings of the C++ simulation library bitsim.

The core of bitsim, without Chrono, OpenCV or MQTT: the motion models of robots and aircraft,
their controllers and estimators, path planning, trajectories and motors, the C++ random
generators, and the printing of the C++ examples. Vectors and matrices
are NumPy arrays.

    import bitsim
    from bitsim.dynamics import FixedWingDynamics, FixedWingParameters, trim_level_flight
"""

from . import _bitsim
from . import (actuators, control, dynamics, estimation, fem, geometry, mesh, planning,
               printing, random, trajectory)

__version__ = _bitsim.__version__
__all__ = ["actuators", "control", "dynamics", "estimation", "fem", "geometry", "mesh",
           "planning", "printing", "random", "trajectory"]
