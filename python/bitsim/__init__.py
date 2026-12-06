"""bitsim: Python bindings of the C++ simulation library bitsim.

The core of bitsim, without Chrono, OpenCV or MQTT: the motion models of robots and aircraft,
their controllers and estimators, path planning, trajectories and motors. Vectors and matrices
are NumPy arrays.

    import bitsim
    from bitsim.dynamics import FixedWingDynamics, FixedWingParameters, trim_level_flight
"""

from . import _bitsim
from . import actuators, control, dynamics, estimation, planning, trajectory

__version__ = _bitsim.__version__
__all__ = ["actuators", "control", "dynamics", "estimation", "planning", "trajectory"]
