\page bitsim_example_planar_quadrotor A quadrotor in two dimensions

A quadrotor has twelve states and four rotors, and most of what makes it hard to control is already there
when it flies in a vertical plane: to move sideways it has to tilt, so that its thrust pushes it that way,
and then it has to tilt back to stop. In that plane it has six states, the position east and down, the roll
and their rates, and two inputs, the thrust and the roll torque. That model,
\ref bitsim::dynamics::PlanarQuadrotorDynamics "PlanarQuadrotorDynamics", is small enough to work through by
hand. This example designs an LQR on it, flies it 3 m east and 1 m up, and then flies the full quadrotor with
the same controller, to show how far the small model goes.

## What you need

Nothing beyond bitsim itself. See \ref bitsim_install.

## The planar quadrotor

With \f$T\f$ the thrust, \f$\tau\f$ the roll torque, \f$c\f$ the drag and z down, as in NED,

\f[
m \ddot y = T \sin\phi - c \dot y, \quad
m \ddot z = m g - T \cos\phi - c \dot z, \quad
J_x \ddot\phi = \tau .
\f]

Rolling right, \f$\phi > 0\f$, tilts the thrust east. It is the quadrotor of
\ref bitsim_example_quadrotor_dynamics held in the plane: no pitch, no yaw and no motion north. It takes the
same \ref bitsim::dynamics::QuadrotorDynamicsConfig "QuadrotorDynamicsConfig", and uses its mass, \f$J_x\f$,
drag and gravity.

At hover, level and still with the thrust carrying the weight, the model is linear for small deviations:
\ref bitsim::dynamics::PlanarQuadrotorDynamics::hover_model "hover_model()" gives

\f[
\ddot y = g \phi - \tfrac{c}{m} \dot y, \quad
\ddot z = -\tfrac{1}{m} T - \tfrac{c}{m} \dot z, \quad
\ddot\phi = \tfrac{1}{J_x} \tau ,
\f]

for the deviations from hover. The thrust moves the drone up and down; the torque rolls it, and the roll moves
it sideways, through \f$g \phi\f$. To go east, the controller has to roll the drone first.

## The LQR

\ref bitsim::control::discretise "discretise()" holds the input over a control period of 10 ms, and
\ref bitsim::control::dlqr "dlqr()" gives the gain, with the weights of Bryson's rule that
\ref bitsim_example_quadrotor_lqr uses too: 0.5 m of position, 0.3 rad of roll, 1 m/s, 2 rad/s, 2 N of
thrust and 0.05 N m of torque. The controller is

\f[
u = u_{hover} - K (x - x_{target}) .
\f]

The gain shows what the linear model says: the thrust only looks at the height, and the torque at the
position east, the roll and their rates.

## The full quadrotor

The same controller then flies the full quadrotor,
\ref bitsim::dynamics::QuadrotorDynamics "QuadrotorDynamics", from its own position east and down, roll and
rates. \ref bitsim::control::quadrotor_mixer "quadrotor_mixer" turns the thrust and the torque into the four
rotor speeds. Both drones start at hover 2 m up; after 1 s, the target moves 3 m east and 1 m up.

A rotor cannot push down, nor spin faster than its motor allows, and the mixer clamps it to what it can do.
A clamped rotor no longer gives only roll: the torques of the others are no longer balanced, and they pitch
and yaw the drone too, out of the plane, where nothing controls it. So the example limits the torque to what
the rotors can give at the thrust of the moment, for both drones, as a flight controller does. Without that
limit, the LQR's first roll is more than the rotors can give, and the full drone leaves the plane.

## Running the example

@code{.sh}
./planar_quadrotor
@endcode

The example exits with an error if either drone does not get to the target, or if the two do not fly the same
way, so it runs as a test too.

## Output

@code
LQR designed on the planar model at hover, K =
  thrust    0.000   -3.893    0.000    0.000   -2.489    0.000
  torque    0.094    0.000    0.337    0.078    0.000    0.062

 time [s]   planar east, up [m]   full east, up [m]   apart [m]
      0.0   ( 0.00,  2.00)          ( 0.00,  2.00)          0.0000
      ...
      1.5   ( 0.41,  2.37)          ( 0.41,  2.37)          0.0011
      2.0   ( 1.70,  2.69)          ( 1.70,  2.69)          0.0007
      2.5   ( 2.55,  2.88)          ( 2.55,  2.88)          0.0003
      3.0   ( 2.88,  2.95)          ( 2.88,  2.95)          0.0005
      ...
      8.0   ( 3.00,  3.00)          ( 3.00,  3.00)          0.0000

          largest roll [rad]   within 0.05 m of the target after [s]
planar                 0.654                                    2.33
full                   0.653                                    2.34

The two were at most 0.0011 m apart; the full drone stayed in the plane
@endcode

The controller was designed on six states and a linear model, and it flies the full twelve-state, nonlinear
quadrotor as it flies the planar one: the two are never more than about a millimetre apart, though the drone
rolls by 0.65 rad, far from the small angles of the linear model. What is left between them is the full
model's own integration, which takes explicit steps where the planar model takes Runge-Kutta ones; the
library's tests show that it halves when the step does. The full drone stays in the plane, to rounding.

## Things to try

- Take out the limit of the torque. How far does the full drone leave the plane, and why does nothing bring it
  back?
- Make the weight on the position 10 times larger. How much more does the drone roll, and when does the limit
  of the torque start to matter?
- Set `config.layout` to the X layout. What changes, and what does not?
- Design the LQR on the full model, with
  \ref bitsim::dynamics::quadrotor_hover_model "quadrotor_hover_model()", as
  \ref bitsim_example_quadrotor_lqr does. How do its gains for the roll compare with these?

## The library

| Class or function | What it does |
| ----------------- | ------------ |
| \ref bitsim::dynamics::PlanarQuadrotorDynamics "PlanarQuadrotorDynamics" | the quadrotor in the vertical plane, and its model at hover |
| \ref bitsim::dynamics::QuadrotorDynamics "QuadrotorDynamics" | the full quadrotor |
| \ref bitsim::dynamics::to_quadrotor_state "to_quadrotor_state", \ref bitsim::dynamics::to_planar_state "to_planar_state" | a planar state as one of the full model, and back |
| \ref bitsim::control::discretise "discretise" | the linear model held over a control period |
| \ref bitsim::control::dlqr "dlqr" | the gain of a discrete LQR |
| \ref bitsim::control::quadrotor_mixer "quadrotor_mixer" | the rotor speeds for a thrust and three torques |

## The code

The Python version, `planar_quadrotor.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python planar_quadrotor.py`. It prints the same as the C++ version.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include planar_quadrotor.cpp
- <b class="tab-title">Python</b>
  \include planar_quadrotor.py

</div>
