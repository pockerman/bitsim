"""Motors on a battery.

A small robot runs its two wheel motors from a 3S lithium polymer pack through an H-bridge driver.
The pack's voltage sags under the load and falls as it drains, the driver loses some of it, and the
motors' speed controllers make up for the difference as long as they can. The example shows the
pack's discharge curve, the motors starting on a full pack, how fast they can go as it drains, and
what the driver costs.

The Python version of battery_powered_motors.cpp; it prints the same.

Usage: python battery_powered_motors.py
"""

from bitsim.actuators import Battery, BatteryParameters, DCMotor, HBridgeParameters
from bitsim.printing import print_title

DT = 0.001     # the step of the simulation [s]
LOAD = 0.1     # the load on each wheel [N m]
TARGET = 25.0  # the speed the wheels are asked for [rad/s], about 240 rpm


class Robot:
    """The two wheel motors of the robot, on the battery through the driver"""

    def __init__(self, state_of_charge, driver):
        self.battery = Battery(BatteryParameters(), state_of_charge)
        self.left = DCMotor(name="left", battery=self.battery, driver=driver)
        self.right = DCMotor(name="right", battery=self.battery, driver=driver)
        for motor in (self.left, self.right):
            motor.load_torque = LOAD

    def set_speed(self, speed):
        self.left.set_speed(speed)
        self.right.set_speed(speed)

    def step(self):
        """The motors draw from the battery during the step, then the battery advances"""
        self.left.step(DT)
        self.right.step(DT)
        self.battery.step(DT)

    def run(self, duration):
        for _ in range(round(duration / DT)):
            self.step()


def discharge(c_rate):
    battery = Battery()
    current = c_rate * battery.parameters.capacity
    print(f"  at {c_rate:.0f} C, {current:.1f} A")
    print("    minutes  charge  open circuit [V]  terminals [V]")
    seconds = 0
    every = round(600.0 / c_rate)
    while not battery.is_cut_off:
        if seconds % every == 0:
            print(f"{seconds / 60.0:11.1f}{battery.state_of_charge * 100.0:7.0f}%"
                  f"{battery.open_circuit_voltage:18.2f}{battery.voltage:15.2f}")
        battery.draw(current)
        battery.step(1.0)
        seconds += 1
    print(f"    cut off after {seconds / 60.0:.1f} minutes, with "
          f"{battery.state_of_charge * 100.0:.0f}% left; {battery.energy_drawn:.2f} W h drawn")


def compare(name, driver):
    flat_out = Robot(1.0, driver)
    flat_out.set_speed(100.0)  # more than the motors can, so the duty cycle is 1
    flat_out.run(2.0)
    from_pack = flat_out.battery.voltage * flat_out.battery.current
    to_motors = sum(m.voltage * m.current for m in (flat_out.left, flat_out.right))
    print(f"    {name:<11}{flat_out.left.speed:13.2f}{from_pack:19.2f}{to_motors:19.2f}"
          f"{100.0 * to_motors / from_pack:11.0f}%")


def main():
    print_title("1. The discharge curve of a 3S lithium polymer pack, 2200 mAh")
    discharge(1.0)
    print()
    discharge(4.0)

    print_title("2. Two wheel motors start on a full pack")
    robot = Robot(1.0, HBridgeParameters.tb6612())
    robot.set_speed(TARGET)
    print(f"  asked for {TARGET:.0f} rad/s with a load of {LOAD:.1f} N m on each, "
          f"through a TB6612FNG")
    print("    time [s]  speed [rad/s]  duty  battery [V]  current [A]")
    # closely at the start, where the motors draw most, then more widely
    now = 0.0
    for time in (0.0, 0.05, 0.1, 0.25, 0.5, 1.0, 1.5, 2.0):
        robot.run(time - now)
        now = time
        print(f"{time:12.2f}{robot.left.speed:15.2f}{robot.left.duty:6.2f}"
              f"{robot.battery.voltage:13.2f}{robot.battery.current:13.2f}")

    print_title("3. As the pack drains")
    print(f"  asked for {TARGET:.0f} rad/s, the wheels reach what the pack lets them")
    print("    charge  battery [V]  duty  speed [rad/s]")
    for charge in (1.0, 0.5, 0.2, 0.05):
        drained = Robot(charge, HBridgeParameters.tb6612())
        drained.set_speed(TARGET)
        drained.run(2.0)
        print(f"{charge * 100.0:9.0f}%{drained.battery.voltage:13.2f}{drained.left.duty:6.2f}"
              f"{drained.left.speed:15.2f}")

    print_title("4. What the driver costs")
    print("  at full duty on a full pack")
    print("    driver     speed [rad/s]  from the pack [W]  to the motors [W]  efficiency")
    compare("TB6612FNG", HBridgeParameters.tb6612())
    compare("L298N", HBridgeParameters.l298n())


if __name__ == "__main__":
    main()
