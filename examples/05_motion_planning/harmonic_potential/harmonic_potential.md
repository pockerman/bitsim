\page bitsim_example_harmonic_potential Planning with a harmonic potential

The potential field of \ref bitsim_example_potential_field pulls the robot towards the goal and
pushes it away from the obstacles. Where the pull and the pushes cancel, the robot stops in a local
minimum, short of the goal: in front of a cup whose mouth faces it, for example. This example plans
with a potential that has no local minima at all, because it solves Laplace's equation, and
compares the two on the same three worlds.

## What you need

bitsim built with the finite elements, `ENABLE_FEM=ON`, the default. See \ref bitsim_install.

## Harmonic functions

A function \f$\phi\f$ is *harmonic* where \f$\nabla^2 \phi = 0\f$: it is then, at every point, the
mean of its values on any circle round that point. So it can have no minimum and no maximum inside
the region: its extremes are on the boundary. Put the goal on the boundary at \f$\phi = 0\f$, and
from anywhere else the potential falls all the way down to it: a robot that follows
\f$-\nabla\phi\f$ cannot stop short.

\ref bitsim::planning::HarmonicPotential "HarmonicPotential" solves for \f$\phi\f$ with the
finite elements of \ref bitsim::fem::PoissonProblem "PoissonProblem", on the mesh of an
\ref bitsim::planning::AdaptiveOccupancyMap "AdaptiveOccupancyMap", fine near the obstacles and
coarse across open floor. The goal's element is held at 0. What the obstacles are matters:

- **Held at 1** (Connolly, Burns and Weiss, 1990): the one potential serves every start. But away
  from the goal it differs from 1 by an amount that falls exponentially with the distance, through
  a door especially, and in double precision it soon *is* 1, with no gradient to follow.
- **Insulated** (Connolly and Grupen, 1993), the default: no flux crosses the obstacles, and the
  start is held at 1. The potential is then that of a current flowing through a plate cut to the
  shape of the free space, from the start to the goal. It falls steadily along the way and its
  flow goes round the obstacles. It is solved for once per start, which on this mesh takes a few
  milliseconds.

The robot then rolls down \f$-\nabla\phi\f$ in steps of a quarter of the element it is in, short
near obstacles and long across open floor. Every step is checked to stay in free elements, and
where the step downhill would leave them, the robot slides along the wall in the way.

## Out of the cup

The cup of \ref bitsim_example_potential_field, its mouth facing the start. The potential field
(purple) rolls into the cup and stops in its local minimum (×). The harmonic potential, shaded from
dark at the start to light at the goal with an isoline every 0.1, has no such minimum: its path
(red) runs downhill over the cup to the goal.

![The potential field trapped in the cup, the harmonic potential round it](harmonic_potential_cup.gif)

The GIF is made by `make_gif.py`, next to this page, with bitsim's Python package and Pillow:
`python make_gif.py`.

## Running the example

@code{.sh}
./harmonic_potential
@endcode

## Output

@code
1. The potential of the warehouse
  insulated obstacles, 1 at the start, 0 at the goal, on a mesh of 556 elements
  reached in 135 steps, 11.12 m

  |                 ##                     |
  | 888887777777777 ## 333333     00000000 |
  | 888888777777777 ## 333333 ### 000000G0 |
  | 888888777777777 ## 333333 ### 00000*00 |
  | 88888     77776 ## 333333 ### 0000**00 |
  | 88888 ### 77666 ## 333333 ### 0000*000 |
  | 88888 ### 77666    333333 ### 0000*000 |
  | 88888 ### 66666    333333 ### 0000*000 |
  | 88888 ### 766********3333 ### 111**000 |
  | 88888 ### 77**6    33*333 ### 111*1111 |
  | 88888 ### 77*66 ## 333*33     111*1111 |
  | 88888 ### 7*777 ## 333**22222111**1111 |
  | 88888 ### 7*777 ## 3333***2221***11111 |
  | 88888 ### 7*777 ## 333222******1111111 |
  | 99999 ### 7*777 ## 2222          11111 |
  | 99999 ### 7*777 ## 2222 ######## 11111 |
  | 99999 ### 7*777 ## 2222 ######## 11111 |
  | 99999 ### 7*777 ## 2222 ######## 11111 |
  | 99999 ### 7*777 ## 2222          11111 |
  | 99999 ### 7*777 ## 2222222222211111111 |
  | 999***    **777 ## 2222222222221111111 |
  | 99**9******8877 ## 2222222222221111111 |
  | 9S9999888888887 ## 2222222222221111111 |
  | 999999888888888 ## 2222222222221111111 |
  |                 ##                     |

2. The three worlds of the potential_field example
  world      planner                 result          path [m]  steps
  room       potential field         reached           7.16     358
  room       harmonic, held          reached           8.08      81
  room       harmonic, insulated     reached           8.02      96
  room       Theta* on the mesh      found             7.06     100
  cup        potential field         local minimum     4.00     200
  cup        harmonic, held          stuck             0.00       0
  cup        harmonic, insulated     reached           8.96      99
  cup        Theta* on the mesh      found             7.89     103
  warehouse  potential field         local minimum    18.00     900
  warehouse  harmonic, held          stuck             0.00       0
  warehouse  harmonic, insulated     reached          11.12     135
  warehouse  Theta* on the mesh      found            10.37     160
  (for Theta*, the elements it expanded)

3. Out of the cup
  reached in 99 steps, 8.96 m

  |                                        |
  | 88888887777766655443322211111100000000 |
  | 88888887777766655443322211111100000000 |
  | 888888877777************11111100000000 |
  | 888888887777*         1**1111100000000 |
  | 888888887777* ####### 11**111000000000 |
  | 888888888777* ####### 111**11000000000 |
  | 888888888887*      ## 1111*****0000000 |
  | 888888888888**8888 ## 11111110***00000 |
  | 9888888888888*8888 ## 1111110000***000 |
  | 999888888888**8888 ## 111111000000*000 |
  | 999**********88888 ## 111111100000**00 |
  | 99S*88888888888888 ## 1111111000000G00 |
  | 999888888888888888 ## 1111111000000000 |
  | 999888888888888888 ## 1111111000000000 |
  | 988888888888888888 ## 1111111100000000 |
  | 888888888888888888 ## 1111111100000000 |
  | 8888888888877      ## 1111111110000000 |
  | 8888888887777 ####### 1111111111000000 |
  | 8888888877777 ####### 1111111111100000 |
  | 8888888877777         2111111111110000 |
  | 88888887777776655443322211111111110000 |
  | 88888887777766655443322221111111111000 |
  | 88888887777766655443322221111111111000 |
  |                                        |

4. From anywhere in the warehouse
  from the 96 free points of a 50 cm lattice, 96 reach the goal; the longest path is 12.11 m

5. Why the obstacles are insulated
  held at 1, the potential at the start differs from 1 by 2.2e-16,
  the rounding of a double, and has no gradient: stuck
  insulated, it falls steadily: 0.695 before the door, 0.348 after it
@endcode

The maps show the potential in tenths, from 9 near the start to 0 at the goal, the obstacles in `#`,
with a blank margin round them where the robot's centre cannot go, and the path in `*`. In the
warehouse the insulated potential falls through the door, where the current concentrates, and the
robot follows it from the start to the goal.

The table compares the planners. On the open room all of them reach the goal; the harmonic paths
are a little longer than the potential field's, as they follow the flow round the boxes rather than
skimming them. In the cup the potential field stops in its local minimum, 4 m along; the insulated
harmonic potential goes over the top of the cup, which faces it, to the goal. In the warehouse the
potential field, without the random walks of \ref bitsim_example_potential_field, is stuck as well,
and the insulated harmonic potential reaches the goal in 11.12 m, against 10.37 m for Theta* on the
same mesh. With held obstacles the harmonic potential is flat at the start of the cup and of the
warehouse, and does not move.

From all 96 free points of a 50 cm lattice over the warehouse, the insulated potential reaches the
goal: there is no local minimum to fall into.

## Things to try

1. Put the start inside the cup. Does the insulated potential still find its way out?
2. Make the finest elements 6.25 cm. How do the path and its length change?
3. Hold the obstacles at 1 in the open room, and move the goal into a corner behind a box. Where
   does the potential become too flat to follow?

## The code

The Python version, `harmonic_potential.py`, uses bitsim's <a href="https://github.com/pockerman/bitsim/tree/master/python">Python package</a>; run it with `python harmonic_potential.py`. It prints the same as the C++ version.

<div class="tabbed">

- <b class="tab-title">C++</b>
  \include harmonic_potential.cpp
- <b class="tab-title">Python</b>
  \include harmonic_potential.py

</div>
