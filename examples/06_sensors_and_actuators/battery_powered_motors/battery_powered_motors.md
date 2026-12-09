\page bitsim_example_battery_powered_motors Motors on a battery

A real robot does not run on an ideal 12 V supply. Its motors draw from a battery pack, whose voltage
sags under the load and falls as it drains, through a motor driver that loses some of it on the way.
This example runs the two wheel motors of a small robot from a 3S lithium polymer pack through an
H-bridge driver, and shows what the robot gets from them: from a full pack, as it drains, and with a
better or a worse driver.

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install.

## The battery

\ref bitsim::actuators::Battery "Battery" is the equivalent circuit of a first-order Thevenin model,
the usual model of a battery in simulation:

- an *open-circuit voltage* that depends on the state of charge: 4.2 V a cell full, 3.8 V half
  full, 3.3 V empty, for lithium polymer;
- a series resistance \f$R_0\f$: under a current I the voltage at the terminals drops by
  \f$R_0 I\f$ at once;
- a *polarisation* \f$R_1\f$ in parallel with \f$C_1\f$: it drops by \f$R_1 I\f$ more, over about
  \f$R_1 C_1\f$, 45 s here, and recovers as slowly when the load goes;
- the state of charge falls with the charge drawn, and a protection cuts the pack off when the
  voltage at its terminals falls below 3.0 V a cell, or the charge runs out.

\ref bitsim::actuators::BatteryParameters::lipo "BatteryParameters::lipo" and
\ref bitsim::actuators::BatteryParameters::nimh "nimh" give the constants of lithium polymer and
nickel metal hydride packs.

## The driver

\ref bitsim::actuators::HBridge "HBridge" switches the pack across a motor with a duty cycle d.
Averaged over a period, the motor sees \f$ d\,V_s \f$, less the resistance of the switches times the
current, and less a fixed drop for drivers built of bipolar transistors, about 2 V for an L298N. The
pack gives \f$ d\,I \f$.

\ref bitsim::actuators::backends::SIM_DCMotorBackend::connect "SIM_DCMotorBackend::connect" puts a
simulated motor on a battery through a driver. Its speed controller still assumes its nominal
12 V, as a board that does not measure its supply would, so the controller's integrator has to
make up for the difference, until the duty cycle reaches 1. Each step, the motors draw from the
battery at the voltage it had at the end of the step before, and then the battery steps with their
current.

## Running the example

@code{.sh}
./battery_powered_motors
@endcode

## Output

@code
1. The discharge curve of a 3S lithium polymer pack, 2200 mAh
  at 1 C, 2.2 A
    minutes  charge  open circuit [V]  terminals [V]
        0.0    100%             12.60          12.60
       10.0     83%             12.08          11.92
       20.0     67%             11.72          11.56
       30.0     50%             11.43          11.26
       40.0     33%             11.23          11.06
       50.0     17%             10.99          10.82
    cut off after 60.0 minutes, with 0% left; 24.88 W h drawn

  at 4 C, 8.8 A
    minutes  charge  open circuit [V]  terminals [V]
        0.0    100%             12.60          12.60
        2.5     83%             12.08          11.43
        5.0     67%             11.72          11.06
        7.5     50%             11.43          10.77
       10.0     33%             11.23          10.57
       12.5     17%             10.99          10.33
       15.0      0%              9.81           9.15
    cut off after 15.0 minutes, with 0% left; 23.84 W h drawn

2. Two wheel motors start on a full pack
  asked for 25 rad/s with a load of 0.1 N m on each, through a TB6612FNG
    time [s]  speed [rad/s]  duty  battery [V]  current [A]
        0.00           0.00  0.00        12.60         0.00
        0.05          15.53  1.00        12.52         1.78
        0.10          22.96  0.97        12.56         0.90
        0.25          23.01  0.90        12.57         0.59
        0.50          23.77  0.91        12.57         0.60
        1.00          24.46  0.93        12.57         0.59
        1.50          24.79  0.94        12.57         0.61
        2.00          24.94  0.95        12.57         0.62

3. As the pack drains
  asked for 25 rad/s, the wheels reach what the pack lets them
    charge  battery [V]  duty  speed [rad/s]
      100%        12.57  0.95          24.94
       50%        11.40  1.00          23.66
       20%        11.04  1.00          22.75
        5%        10.47  1.00          21.32

4. What the driver costs
  at full duty on a full pack
    driver     speed [rad/s]  from the pack [W]  to the motors [W]  efficiency
    TB6612FNG          26.59               8.18               8.07         99%
    L298N              21.73               7.89               6.57         83%
@endcode

**The discharge curve.** At 1 C, 2.2 A, the pack lasts an hour and gives 24.9 W h; its voltage
falls steeply at first and last, and slowly in between. At 4 C it lasts a quarter of an hour, and
its terminals sit 0.6 to 0.7 V below the open-circuit voltage, so the pack gives less energy:
23.8 W h.

**The start.** To start, both motors take the full duty cycle and draw 1.8 A together, which sags
the pack by 80 mV. Then the speed controllers settle to a duty cycle of about 0.9 and 0.6 A, and
the integrators bring the wheels to the 25 rad/s they were asked for.

**As the pack drains.** On a full pack the wheels reach 25 rad/s with duty to spare. At half charge
the pack gives 11.4 V and the duty cycle is already 1: the wheels cannot go faster than 23.7 rad/s,
and at 5 % no faster than 21.3. A robot that drives at a set speed slows down as its battery drains.

**The driver.** The TB6612FNG loses 1 % of the power in its MOSFETs. The L298N loses 2 V across its
bipolar transistors, 17 % of the power, and the wheels flat out are 5 rad/s slower.

## Things to try

1. Run the robot on 8 NiMH AA cells, `BatteryParameters::nimh(8, 2.0)`. How does the flatter curve
   change the speed as it drains?
2. Raise the load until the TB6612FNG's current limit, 3.2 A, comes in.
3. Give the controller the battery's real voltage in its feedforward. Does the robot hold its speed
   further into the pack?

## The code

The Python version, `battery_powered_motors.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python battery_powered_motors.py`. It prints the same as the C++ version.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include battery_powered_motors.cpp
- <b class="tab-title">Python</b>
  \include battery_powered_motors.py

</div>
