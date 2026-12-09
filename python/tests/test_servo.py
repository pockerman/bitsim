"""bitsim.actuators: a simulated hobby servo."""

import pytest

from bitsim.actuators import Battery, BatteryParameters, Servo, ServoParameters


def test_moves_to_the_commanded_angle():
    servo = Servo(name="steering")
    assert servo.angle == pytest.approx(0.0)
    servo.set_angle(0.4)
    fastest = 0.0
    for _ in range(500):
        servo.step(0.001)
        fastest = max(fastest, servo.speed)
    p = ServoParameters()
    assert fastest <= p.max_speed
    assert servo.angle == pytest.approx(servo.target_angle, abs=p.deadband_angle + 1e-12)
    assert servo.target_angle == pytest.approx(p.pulse_to_angle(p.angle_to_pulse(0.4)))
    assert servo.name == "steering"


def test_load_and_battery():
    pack = Battery(BatteryParameters.nimh(5, 2.0))
    servo = Servo(ServoParameters.micro(), battery=pack)
    assert servo.battery is pack
    servo.load_torque = 2.0  # over its stall torque: it is driven to its end stop
    for _ in range(1000):
        servo.step(0.001)
        pack.step(0.001)
    assert servo.angle == pytest.approx(ServoParameters.micro().max_angle)
    assert servo.current > 0.5
    assert pack.charge_drawn > 0.0
    assert ServoParameters.standard().stall_torque == pytest.approx(1.0)
