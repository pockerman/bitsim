"""bitsim.trajectory and bitsim.actuators."""

import math

import pytest

from bitsim.actuators import (BLDCMotor, BLDCMotorParameters, DCMotor, DCMotorParameters,
                              DCEquivalentState, dc_equivalent_step)
from bitsim.trajectory import (CubicTimeScaling, QuinticTimeScaling, RoundedRectangle,
                               TrapezoidalTimeScaling)


@pytest.mark.parametrize("scaling", [CubicTimeScaling(2.0), QuinticTimeScaling(2.0),
                                     TrapezoidalTimeScaling.with_accel_share(2.0, 0.25)])
def test_time_scalings_go_from_0_to_1_and_stop(scaling):
    assert scaling.s(0.0) == pytest.approx(0.0) and scaling.s(2.0) == pytest.approx(1.0)
    assert scaling.ds(0.0) == pytest.approx(0.0) and scaling.ds(2.0) == pytest.approx(0.0)
    assert scaling.s(1.0) == pytest.approx(0.5)


def test_rounded_rectangle():
    r = RoundedRectangle(1.0, 0.5, 0.2)
    assert r.distance(1.0, 0.0) == pytest.approx(0.0, abs=1.0e-12)
    assert r.perimeter == pytest.approx(4 * (1.0 - 0.2) + 4 * (0.5 - 0.2) + 2 * math.pi * 0.2)


def test_dc_motor_reaches_the_target_speed():
    m = DCMotor(DCMotorParameters())
    m.set_speed(5.0)
    for _ in range(2000):  # 2 s
        m.step(0.001)
    assert m.speed == pytest.approx(5.0, rel=0.02)
    assert m.angle > 0.0


def test_bldc_dc_equivalent_runs_up_to_the_no_load_speed():
    p = BLDCMotorParameters()
    s = DCEquivalentState()
    for _ in range(20000):  # 2 s
        s = dc_equivalent_step(p, s, p.V_supply, 0.0, 1.0e-4)
    assert s.w == pytest.approx(p.V_supply / p.Ke, rel=0.01)
    assert BLDCMotor.hall_code(0.1) in range(1, 7)
