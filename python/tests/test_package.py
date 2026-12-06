"""The package: its version and its submodules."""

import bitsim


def test_version_is_bitsims():
    major, minor, patch = (int(v) for v in bitsim.__version__.split("."))
    assert major >= 5


def test_submodules_export_their_names():
    from bitsim import control, dynamics
    assert "FixedWingDynamics" in dynamics.__all__
    assert control.PIDController is bitsim._bitsim.control.PIDController
