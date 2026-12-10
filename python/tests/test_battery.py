"""bitsim.actuators: the battery, the motor driver, and a motor on them."""

import pytest

from bitsim.actuators import Battery, BatteryParameters, DCMotor, HBridge, HBridgeParameters


def test_battery_drains_and_sags():
    battery = Battery()
    assert battery.voltage == pytest.approx(12.6)
    for _ in range(1800):
        battery.draw(2.2)
        battery.step(1.0)
    assert battery.state_of_charge == pytest.approx(0.5)
    assert battery.charge_drawn == pytest.approx(1.1)
    assert battery.voltage < battery.open_circuit_voltage
    assert BatteryParameters.nimh(8, 2.0).open_circuit_voltage(1.0) == pytest.approx(11.2)
    with pytest.raises(ValueError):
        Battery(BatteryParameters(), 1.5)


def test_driver():
    l298n = HBridge(HBridgeParameters.l298n())
    assert l298n.output_voltage(0.5, 12.0, 1.0) == pytest.approx(3.7)
    assert l298n.supply_current(0.5, 1.0) == pytest.approx(0.5)
    assert l298n.is_limiting(2.5)


def test_motor_on_a_battery():
    battery = Battery()
    motor = DCMotor(name="left", battery=battery, driver=HBridgeParameters.tb6612())
    motor.load_torque = 0.1
    assert motor.load_torque == pytest.approx(0.1)
    motor.set_speed(20.0)
    for _ in range(2000):
        motor.step(0.001)
        battery.step(0.001)
    assert motor.speed == pytest.approx(20.0, abs=0.5)
    assert motor.battery is battery
    assert motor.supply_current > 0.0
    assert battery.charge_drawn > 0.0
    assert 0.0 < motor.duty < 1.0

    # without a battery, the ideal supply
    alone = DCMotor()
    assert alone.battery is None
    assert alone.supply_current == 0.0


def test_battery_monitor():
    import math

    from bitsim.sensors import BatteryMonitorSensor, SIM_BatteryMonitorBackend

    battery = Battery(BatteryParameters(), 0.8)
    backend = SIM_BatteryMonitorBackend()
    backend.battery = battery
    monitor = BatteryMonitorSensor(backend)
    monitor.init()

    battery.draw(2.0)
    battery.step(0.1)
    values = monitor.read_values()
    assert monitor.voltage == pytest.approx(battery.voltage)
    assert monitor.current == pytest.approx(2.0)
    assert monitor.state_of_charge is None  # an INA219 does not know it
    assert math.isnan(values[2])
    assert not monitor.is_cut_off

    errors = SIM_BatteryMonitorBackend.Errors()
    errors.report_soc = True
    backend.errors = errors
    monitor.read_values()
    assert monitor.state_of_charge == pytest.approx(battery.state_of_charge)
